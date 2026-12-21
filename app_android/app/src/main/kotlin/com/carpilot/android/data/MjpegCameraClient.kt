package com.carpilot.android.data

import android.graphics.Bitmap
import android.graphics.BitmapFactory
import com.carpilot.android.core.MjpegFrameParser
import java.io.IOException
import java.net.ConnectException
import java.net.SocketTimeoutException
import java.net.UnknownHostException
import java.util.concurrent.TimeUnit
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.currentCoroutineContext
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import okhttp3.Call
import okhttp3.OkHttpClient
import okhttp3.Request

sealed interface CameraState {
    data object Idle : CameraState
    data object Connecting : CameraState
    data object Streaming : CameraState
    data class Retrying(val message: String) : CameraState
}

/**
 * MJPEG reader mirroring the desktop reference: web_video_server on :8080,
 * /stream?topic=/image_raw&type=mjpeg, JPEG boundaries parsed from raw bytes.
 */
class MjpegCameraClient(private val listener: Listener) {
    interface Listener {
        fun onCameraState(state: CameraState)
        fun onCameraFrame(bitmap: Bitmap, timestampNanos: Long)
    }

    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
    private val http = OkHttpClient.Builder()
        .connectTimeout(3, TimeUnit.SECONDS)
        .readTimeout(0, TimeUnit.MILLISECONDS)
        .retryOnConnectionFailure(false)
        .build()
    private var job: Job? = null
    @Volatile
    private var activeCall: Call? = null
    @Volatile
    private var generation = 0

    fun start(host: String, port: Int, topic: String = "/image_raw") {
        stop()
        val token = ++generation
        val hostPart = if (host.contains(':') && !host.startsWith("[")) "[$host]" else host
        val url = "http://$hostPart:$port/stream?topic=$topic&type=mjpeg"
        listener.onCameraState(CameraState.Connecting)
        job = scope.launch {
            var firstAttempt = true
            while (currentCoroutineContext().isActive && token == generation) {
                listener.onCameraState(if (firstAttempt) CameraState.Connecting else CameraState.Retrying("画面中断，正在重连…"))
                firstAttempt = false
                try {
                    val call = http.newCall(Request.Builder().url(url).build())
                    activeCall = call
                    call.execute().use { response ->
                        if (!response.isSuccessful) throw IOException("HTTP ${response.code}")
                        val stream = response.body?.byteStream() ?: throw IOException("empty body")
                        val parser = MjpegFrameParser()
                        val chunk = ByteArray(16 * 1024)
                        var streaming = false
                        while (currentCoroutineContext().isActive && token == generation) {
                            val count = stream.read(chunk)
                            if (count < 0) break
                            if (count == 0) continue
                            for (frame in parser.feed(chunk, 0, count)) {
                                val bitmap = BitmapFactory.decodeByteArray(frame, 0, frame.size) ?: continue
                                if (token != generation) break
                                if (!streaming) {
                                    streaming = true
                                    listener.onCameraState(CameraState.Streaming)
                                }
                                listener.onCameraFrame(bitmap, System.nanoTime())
                            }
                        }
                    }
                    if (token == generation && currentCoroutineContext().isActive) {
                        listener.onCameraState(CameraState.Retrying("画面中断，正在重连…"))
                    }
                } catch (e: CancellationException) {
                    throw e
                } catch (e: Exception) {
                    if (token == generation && currentCoroutineContext().isActive) {
                        listener.onCameraState(CameraState.Retrying(describeFailure(e)))
                    }
                } finally {
                    activeCall = null
                }
                if (token == generation) delay(1500)
            }
        }
    }

    fun stop() {
        ++generation
        job?.cancel()
        job = null
        activeCall?.cancel()
        activeCall = null
        listener.onCameraState(CameraState.Idle)
    }

    fun shutdown() {
        stop()
        scope.cancel()
    }

    private fun describeFailure(e: Exception): String = when (e) {
        is UnknownHostException -> "找不到画面服务主机"
        is ConnectException -> "无法连接画面服务（8080）"
        is SocketTimeoutException -> "画面服务连接超时"
        is IOException -> if (e.message?.startsWith("HTTP ") == true) "画面服务${e.message}" else "画面中断，正在重连…"
        else -> "画面服务异常，正在重连…"
    }
}
