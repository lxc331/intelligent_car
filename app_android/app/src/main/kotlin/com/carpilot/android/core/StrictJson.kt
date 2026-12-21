package com.carpilot.android.core

/**
 * A deliberately small, strict JSON reader for model output.
 *
 * Unlike a lenient parser it rejects duplicate fields, trailing tokens, comments and
 * non-finite numbers. Robot movement plans should never depend on an ambiguous parse.
 */
sealed interface JsonValue
data class JsonObject(val fields: Map<String, JsonValue>) : JsonValue
data class JsonArray(val values: List<JsonValue>) : JsonValue
data class JsonString(val value: String) : JsonValue
data class JsonNumber(val raw: String) : JsonValue {
    fun asDouble(): Double = raw.toDouble()
    fun asIntOrNull(): Int? {
        if (raw.contains('.') || raw.contains('e') || raw.contains('E')) return null
        return raw.toLongOrNull()?.takeIf { it in Int.MIN_VALUE..Int.MAX_VALUE }?.toInt()
    }
}
data class JsonBoolean(val value: Boolean) : JsonValue
data object JsonNull : JsonValue

class JsonParseException(message: String) : Exception(message)

object StrictJson {
    fun parse(text: String): JsonValue = Parser(text).parseDocument()

    private class Parser(private val source: String) {
        private var position = 0

        fun parseDocument(): JsonValue {
            skipWhitespace()
            val value = parseValue(0)
            skipWhitespace()
            if (position != source.length) fail("结尾有多余内容")
            return value
        }

        private fun parseValue(depth: Int): JsonValue {
            if (depth > 32) fail("嵌套层数过多")
            if (position >= source.length) fail("内容不完整")
            return when (source[position]) {
                '{' -> parseObject(depth + 1)
                '[' -> parseArray(depth + 1)
                '"' -> JsonString(parseString())
                't' -> parseLiteral("true", JsonBoolean(true))
                'f' -> parseLiteral("false", JsonBoolean(false))
                'n' -> parseLiteral("null", JsonNull)
                else -> parseNumber()
            }
        }

        private fun parseObject(depth: Int): JsonObject {
            position++ // {
            skipWhitespace()
            val fields = LinkedHashMap<String, JsonValue>()
            if (peek('}')) {
                position++
                return JsonObject(fields)
            }
            while (true) {
                skipWhitespace()
                if (!peek('"')) fail("字段名必须是字符串")
                val key = parseString()
                if (fields.containsKey(key)) fail("字段重复：$key")
                skipWhitespace()
                expect(':')
                skipWhitespace()
                fields[key] = parseValue(depth)
                skipWhitespace()
                when {
                    peek(',') -> position++
                    peek('}') -> {
                        position++
                        return JsonObject(fields)
                    }
                    else -> fail("对象缺少逗号或右花括号")
                }
            }
        }

        private fun parseArray(depth: Int): JsonArray {
            position++ // [
            skipWhitespace()
            val values = ArrayList<JsonValue>()
            if (peek(']')) {
                position++
                return JsonArray(values)
            }
            while (true) {
                skipWhitespace()
                values += parseValue(depth)
                skipWhitespace()
                when {
                    peek(',') -> position++
                    peek(']') -> {
                        position++
                        return JsonArray(values)
                    }
                    else -> fail("数组缺少逗号或右方括号")
                }
            }
        }

        private fun parseString(): String {
            position++ // opening quote
            val result = StringBuilder()
            while (position < source.length) {
                val c = source[position++]
                when {
                    c == '"' -> return result.toString()
                    c.code < 0x20 -> fail("字符串包含未转义的控制字符")
                    c == '\\' -> {
                        if (position >= source.length) fail("转义序列不完整")
                        when (val escaped = source[position++]) {
                            '"', '\\', '/' -> result.append(escaped)
                            'b' -> result.append('\b')
                            'f' -> result.append('\u000C')
                            'n' -> result.append('\n')
                            'r' -> result.append('\r')
                            't' -> result.append('\t')
                            'u' -> {
                                if (position + 4 > source.length) fail("Unicode 转义不完整")
                                val hex = source.substring(position, position + 4)
                                if (!hex.all { it.isDigit() || it.lowercaseChar() in 'a'..'f' }) fail("Unicode 转义无效")
                                result.append(hex.toInt(16).toChar())
                                position += 4
                            }
                            else -> fail("未知转义字符：$escaped")
                        }
                    }
                    else -> result.append(c)
                }
            }
            fail("字符串未闭合")
        }

        private fun parseNumber(): JsonNumber {
            val start = position
            if (peek('-')) position++
            if (position >= source.length || !source[position].isDigit()) fail("数字格式无效")
            if (source[position] == '0') {
                position++
            } else {
                while (position < source.length && source[position].isDigit()) position++
            }
            if (position < source.length && source[position] == '.') {
                position++
                val fractionStart = position
                while (position < source.length && source[position].isDigit()) position++
                if (position == fractionStart) fail("小数点后缺少数字")
            }
            if (position < source.length && (source[position] == 'e' || source[position] == 'E')) {
                position++
                if (position < source.length && (source[position] == '+' || source[position] == '-')) position++
                val exponentStart = position
                while (position < source.length && source[position].isDigit()) position++
                if (position == exponentStart) fail("指数部分缺少数字")
            }
            val raw = source.substring(start, position)
            if (!raw.toDouble().isFinite()) fail("数字超出有限范围")
            return JsonNumber(raw)
        }

        private fun parseLiteral(literal: String, value: JsonValue): JsonValue {
            if (!source.startsWith(literal, position)) fail("无法识别的值")
            position += literal.length
            return value
        }

        private fun skipWhitespace() {
            while (position < source.length && source[position] in charArrayOf(' ', '\n', '\r', '\t')) position++
        }

        private fun peek(expected: Char): Boolean = position < source.length && source[position] == expected

        private fun expect(expected: Char) {
            if (!peek(expected)) fail("缺少 '$expected'")
            position++
        }

        private fun fail(message: String): Nothing = throw JsonParseException("JSON 格式错误：$message（位置 $position）")
    }
}
