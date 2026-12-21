package com.carpilot.android.core

import java.io.ByteArrayOutputStream

/** Incrementally extracts JPEG images (SOI .. EOI) from arbitrarily chunked MJPEG bytes. */
class MjpegFrameParser(private val maxFrameBytes: Int = 5 * 1024 * 1024) {
    private val buffer = ByteArrayOutputStream(128 * 1024)
    private var insideFrame = false
    private var previous = -1

    fun feed(chunk: ByteArray, offset: Int = 0, length: Int = chunk.size): List<ByteArray> {
        val frames = ArrayList<ByteArray>(2)
        var index = offset
        val end = (offset + length).coerceAtMost(chunk.size)
        while (index < end) {
            val value = chunk[index++].toInt() and 0xFF
            if (!insideFrame) {
                if (previous == 0xFF && value == 0xD8) {
                    buffer.reset()
                    buffer.write(0xFF)
                    buffer.write(0xD8)
                    insideFrame = true
                }
                previous = if (value == 0xFF) 0xFF else -1
            } else {
                buffer.write(value)
                if (previous == 0xFF && value == 0xD9) {
                    frames += buffer.toByteArray()
                    buffer.reset()
                    insideFrame = false
                    previous = -1
                } else {
                    previous = value
                }
                if (insideFrame && buffer.size() > maxFrameBytes) {
                    buffer.reset()
                    insideFrame = false
                    previous = -1
                }
            }
        }
        return frames
    }

    fun reset() {
        buffer.reset()
        insideFrame = false
        previous = -1
    }
}
