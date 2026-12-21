package com.carpilot.android.core

import java.net.URI

enum class AiProvider(val label: String, val defaultBaseUrl: String, val defaultModel: String) {
    DEEPSEEK("DeepSeek", "https://api.deepseek.com", "deepseek-flash"),
    QWEN("通义千问", "https://dashscope.aliyuncs.com/compatible-mode/v1", "qwen-plus"),
    CUSTOM("自定义", "", ""),
}

data class AiConfig(
    val provider: AiProvider = AiProvider.DEEPSEEK,
    val baseUrl: String = AiProvider.DEEPSEEK.defaultBaseUrl,
    val model: String = AiProvider.DEEPSEEK.defaultModel,
    val apiKey: String = "",
) {
    val endpoint: String get() = AiEndpoint.chatCompletions(baseUrl)
}

object AiEndpoint {
    private val localHttpHosts = setOf("localhost", "127.0.0.1", "::1", "[::1]", "10.0.2.2", "10.0.3.2")

    /** Returns a user-facing error, or null when the base URL is safe to call. */
    fun validateBaseUrl(input: String): String? {
        val raw = input.trim()
        if (raw.isEmpty()) return "请填写 API 地址"
        val uri = try {
            URI(raw)
        } catch (_: Exception) {
            return "API 地址格式不正确"
        }
        val scheme = uri.scheme?.lowercase()
        if (scheme != "https" && scheme != "http") return "API 地址必须以 https:// 开头"
        val host = uri.host?.lowercase() ?: return "API 地址缺少主机名"
        if (scheme == "http" && host !in localHttpHosts) return "仅本机/模拟器调试地址允许 http://，其他地址请使用 https://"
        if (uri.userInfo != null) return "API 地址不能包含用户名或密码"
        if (uri.rawQuery != null || uri.rawFragment != null) return "API 地址不能包含查询参数或 # 片段"
        val path = uri.path.orEmpty().trimEnd('/')
        if (path.endsWith("/chat/completions") || path.endsWith("/audio/transcriptions")) {
            return "请填写服务根地址或 /v1 地址，不要包含具体接口路径"
        }
        if (raw.any { it.isWhitespace() }) return "API 地址不能包含空白字符"
        return null
    }

    fun chatCompletions(baseUrl: String): String = baseUrl.trim().trimEnd('/') + "/chat/completions"

    fun validate(config: AiConfig): String? {
        validateBaseUrl(config.baseUrl)?.let { return it }
        if (config.model.isBlank()) return "请填写模型名称"
        if (config.model.any { it.isWhitespace() }) return "模型名称不能包含空白字符"
        if (config.apiKey.isBlank()) return "请填写 API Key（仅保存在本次运行内存中）"
        return null
    }
}
