package com.carpilot.android.data

import com.carpilot.android.core.RosPayloads
import java.net.ConnectException
import java.net.SocketTimeoutException
import java.net.UnknownHostException
import java.util.concurrent.TimeUnit
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.Response
import okhttp3.WebSocket
import okhttp3.WebSocketListener

/** One rosbridge WebSocket session. Reconnect policy belongs to AppViewModel. */
class RosBridgeClient(
    host: String,
    port: Int,
    private val listener: Listener,
) {
    interface Listener {
        fun onBridgeOpen()
        fun onBridgeMessage(text: String)
        fun onBridgeClosed(reason: String)
    }

    private val displayHost = host
    private val url = "ws://${urlHost(host)}:$port/"
    private val http = OkHttpClient.Builder()
        .connectTimeout(4, TimeUnit.SECONDS)
        .readTimeout(0, TimeUnit.MILLISECONDS)
        .pingInterval(4, TimeUnit.SECONDS)
        .retryOnConnectionFailure(false)
        .build()

    @Volatile
    private var socketOpen = false
    private var notifiedClose = false

    private val socket = http.newWebSocket(
        Request.Builder().url(url).build(),
        object : WebSocketListener() {
            override fun onOpen(webSocket: WebSocket, response: Response) {
                socketOpen = true
                listener.onBridgeOpen()
                webSocket.send(RosPayloads.subscribe(RosPayloads.ODOM_TOPIC, 100))
                webSocket.send(RosPayloads.subscribe(RosPayloads.BATTERY_TOPIC, 1000))
            }

            override fun onMessage(webSocket: WebSocket, text: String) {
                listener.onBridgeMessage(text)
            }

            override fun onClosing(webSocket: WebSocket, code: Int, reason: String) {
                socketOpen = false
                webSocket.close(code, reason)
                notifyClosedOnce("服务端关闭了连接（$code）")
            }

            override fun onClosed(webSocket: WebSocket, code: Int, reason: String) {
                socketOpen = false
                notifyClosedOnce("连接已关闭（$code）")
            }

            override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) {
                socketOpen = false
                notifyClosedOnce(describeFailure(t))
            }
        },
    )

    @Synchronized
    private fun notifyClosedOnce(reason: String) {
        if (notifiedClose) return
        notifiedClose = true
        listener.onBridgeClosed(reason)
    }

    val isOpen: Boolean get() = socketOpen

    fun send(text: String): Boolean = socketOpen && socket.send(text)

    fun close() {
        socketOpen = false
        socket.close(1000, "client disconnect")
    }

    fun cancel() {
        socketOpen = false
        socket.cancel()
    }

    private fun describeFailure(t: Throwable): String = when (t) {
        is UnknownHostException -> "无法找到主机 $displayHost，请检查车辆地址"
        is ConnectException -> "无法连接车辆，请检查 Wi‑Fi、地址与端口"
        is SocketTimeoutException -> "连接车辆超时，请检查是否在同一网络"
        else -> "连接中断（${t.javaClass.simpleName}）"
    }

    private fun urlHost(host: String): String =
        if (host.contains(':') && !host.startsWith("[")) "[$host]" else host
}
