package com.fusiongnss.nmea

import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.channels.BufferOverflow
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.launch
import java.net.InetAddress
import java.net.InetSocketAddress
import java.net.ServerSocket
import java.net.Socket

/**
 * Simple multi-client NMEA TCP server. RaceChrono connects as a TCP client
 * ("NMEA over TCP/IP"); each sentence batch is pushed to all connected clients.
 *
 * Every client has its own bounded queue and writer, so [broadcast] never blocks and a
 * stalled client only loses its own oldest batches (always whole ones).
 */
class NmeaTcpServer(private val scope: CoroutineScope) {

    private class Client(val socket: Socket) {
        val queue = Channel<ByteArray>(QUEUE_BATCHES, BufferOverflow.DROP_OLDEST)

        fun close() {
            queue.cancel()
            runCatching { socket.close() } // also unblocks a writer stuck in write()
        }
    }

    private val lock = Any()
    private var serverSocket: ServerSocket? = null // guarded by lock
    private val clients = mutableListOf<Client>() // guarded by lock

    private val _clientCount = MutableStateFlow(0)
    val clientCount: StateFlow<Int> = _clientCount
    private val _error = MutableStateFlow<String?>(null)
    val error: StateFlow<String?> = _error

    fun start(bindLocalhostOnly: Boolean, port: Int) {
        stop()
        var ss: ServerSocket? = null
        try {
            val addr = if (bindLocalhostOnly) InetAddress.getByName("127.0.0.1") else null
            val server = ServerSocket()
            ss = server
            server.reuseAddress = true // restart on the same port while old connections linger
            server.bind(InetSocketAddress(addr, port), 4)
            synchronized(lock) { serverSocket = server }
            _error.value = null
            scope.launch(Dispatchers.IO) { acceptLoop(server) }
        } catch (e: Exception) {
            runCatching { ss?.close() }
            _error.value = "TCP bind failed: ${e.message}"
        }
    }

    private fun acceptLoop(server: ServerSocket) {
        while (!server.isClosed) {
            var sock: Socket? = null
            try {
                sock = server.accept()
                sock.tcpNoDelay = true // latency matters for RaceChrono
                sock.sendBufferSize = SEND_BUFFER_BYTES // don't hoard stale data in the kernel
                val client = Client(sock)
                synchronized(lock) {
                    if (serverSocket !== server) { // stop() won the race
                        client.close()
                        return
                    }
                    clients.add(client)
                    _clientCount.value = clients.size
                }
                scope.launch(Dispatchers.IO) { writeLoop(client) }
            } catch (_: Exception) {
                runCatching { sock?.close() }
                if (sock == null) break // accept itself failed
            }
        }
    }

    private suspend fun writeLoop(client: Client) {
        try {
            val out = client.socket.getOutputStream()
            for (batch in client.queue) {
                out.write(batch)
                out.flush()
            }
        } catch (_: Exception) {
            // disconnected or closed by stop()
        } finally {
            remove(client)
        }
    }

    private fun remove(client: Client) {
        client.close()
        synchronized(lock) {
            if (clients.remove(client)) _clientCount.value = clients.size
        }
    }

    fun broadcast(data: String) {
        val bytes = data.toByteArray(Charsets.US_ASCII)
        synchronized(lock) {
            for (c in clients) c.queue.trySend(bytes)
        }
    }

    fun stop() {
        synchronized(lock) {
            runCatching { serverSocket?.close() }
            serverSocket = null
            for (c in clients) c.close()
            clients.clear()
            _clientCount.value = 0
        }
    }

    private companion object {
        const val QUEUE_BATCHES = 10
        const val SEND_BUFFER_BYTES = 8 * 1024
    }
}
