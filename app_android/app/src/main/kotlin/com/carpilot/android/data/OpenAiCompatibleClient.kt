package com.carpilot.android.data

import com.carpilot.android.core.AiConfig
import java.io.IOException
import java.net.SocketTimeoutException
import java.net.UnknownHostException
import java.util.concurrent.TimeUnit
import javax.net.ssl.SSLException
import kotlin.coroutines.resume
import kotlin.coroutines.resumeWithException
import kotlinx.coroutines.suspendCancellableCoroutine
import okhttp3.Call
import okhttp3.Callback
import okhttp3.MediaType.Companion.toMediaType
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.RequestBody.Companion.toRequestBody
import okhttp3.Response
import org.json.JSONArray
import org.json.JSONObject

class AiException(message: String) : Exception(message)

/** Minimal, non-streaming OpenAI-compatible chat-completions client. Keys are never logged. */
class OpenAiCompatibleClient {
    private val http = OkHttpClient.Builder()
        .connectTimeout(10, TimeUnit.SECONDS)
        .readTimeout(50, TimeUnit.SECONDS)
        .writeTimeout(15, TimeUnit.SECONDS)
        .callTimeout(60, TimeUnit.SECONDS)
        .retryOnConnectionFailure(false)
        .build()

    suspend fun complete(
        config: AiConfig,
        systemPrompt: String,
        userPrompt: String,
        maxTokens: Int = 2048,
    ): String = suspendCancellableCoroutine { continuation ->
        try {
            val payload = JSONObject()
                .put("model", config.model.trim())
                .put("stream", false)
                .put("max_tokens", maxTokens)
                .put("temperature", 0.1)
                .put("messages", JSONArray()
                    .put(JSONObject().put("role", "system").put("content", systemPrompt))
                    .put(JSONObject().put("role", "user").put("content", userPrompt)))
            val endpoint = config.endpoint
            val lowerEndpoint = endpoint.lowercase()
            if (lowerEndpoint.startsWith("https://api.deepseek.com")) {
                payload.put("thinking", JSONObject().put("type", "disabled"))
            }
            if (lowerEndpoint.contains("dashscope.aliyuncs.com") && config.model.trim().lowercase().startsWith("qwen")) {
                payload.put("enable_thinking", false)
            }
            val request = Request.Builder()
                .url(endpoint)
                .header("Authorization", "Bearer ${config.apiKey.trim()}")
                .header("Accept", "application/json")
                .post(payload.toString().toRequestBody("application/json; charset=utf-8".toMediaType()))
                .build()
            val call = http.newCall(request)
            continuation.invokeOnCancellation { call.cancel() }
            call.enqueue(object : Callback {
                override fun onFailure(call: Call, e: IOException) {
                    if (!continuation.isActive) return
                    continuation.resumeWithException(AiException(describeNetworkError(e)))
                }

                override fun onResponse(call: Call, response: Response) {
                    if (!continuation.isActive) {
                        response.close()
                        return
                    }
                    try {
                        response.use {
                            val body = it.body?.string().orEmpty()
                            if (!it.isSuccessful) throw AiException(describeHttpError(it.code))
                            val content = extractContent(body)
                            if (continuation.isActive) continuation.resume(content)
                        }
                    } catch (e: AiException) {
                        if (continuation.isActive) continuation.resumeWithException(e)
                    } catch (e: Exception) {
                        if (continuation.isActive) continuation.resumeWithException(AiException("模型返回了无法解析的数据"))
                    }
                }
            })
        } catch (e: Exception) {
            continuation.resumeWithException(AiException("无法创建模型请求，请检查 API 配置"))
        }
    }

    private fun extractContent(body: String): String {
        val root = try {
            JSONObject(body)
        } catch (_: Exception) {
            throw AiException("模型返回了无法解析的数据")
        }
        val choices = root.optJSONArray("choices") ?: throw AiException("模型响应缺少 choices")
        val first = choices.optJSONObject(0) ?: throw AiException("模型没有返回内容")
        val message = first.optJSONObject("message") ?: throw AiException("模型响应缺少 message")
        val raw = message.opt("content")
        val text = when (raw) {
            is String -> raw
            is JSONArray -> buildString {
                for (i in 0 until raw.length()) {
                    val part = raw.optJSONObject(i)
                    append(part?.optString("text").orEmpty())
                }
            }
            else -> ""
        }
        if (text.isBlank()) throw AiException("模型没有返回可用的文本内容")
        return text
    }

    private fun describeHttpError(code: Int): String = when (code) {
        400 -> "模型拒绝了请求（HTTP 400），请检查模型名称与参数"
        401, 403 -> "API Key 无效或没有访问权限（HTTP $code）"
        404 -> "接口地址或模型不存在（HTTP 404），请检查地址和模型名"
        429 -> "请求过于频繁或额度不足（HTTP 429）"
        in 500..599 -> "模型服务暂时不可用（HTTP $code），请稍后重试"
        else -> "模型请求失败（HTTP $code）"
    }

    private fun describeNetworkError(e: IOException): String = when (e) {
        is UnknownHostException -> "无法连接模型服务：域名解析失败"
        is SocketTimeoutException -> "模型服务响应超时，请稍后重试"
        is SSLException -> "安全连接失败，请检查 API 地址与证书"
        else -> "无法连接模型服务，请检查手机网络和 API 地址"
    }
}
