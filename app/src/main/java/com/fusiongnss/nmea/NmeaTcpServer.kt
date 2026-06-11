package com.fusiongnss.nmea

import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.launch
import java.io.OutputStream
import java.net.InetAddress
import java.net.ServerSocket
import java.net.Socket
import java.util.concurrent.CopyOnWriteArrayList

/**
 * Simple multi-client NMEA TCP server. RaceChrono connects as a TCP client
 * ("NMEA over TCP/IP"); each sentence batch is pushed to all connected clients.
 */
class NmeaTcpServer(private val scope: CoroutineScope) {

    private var serverSocket: ServerSocket? = null
    private var acceptJob: Job? = null
    private val clients = CopyOnWriteArrayList<Pair<Socket, OutputStream>>()

    private val _clientCount = MutableStateFlow(0)
    val clientCount: StateFlow<Int> = _clientCount
    private val _error = MutableStateFlow<String?>(null)
    val error: StateFlow<String?> = _error

    fun start(bindLocalhostOnly: Boolean, port: Int) {
        stop()
        try {
            val addr = if (bindLocalhostOnly) InetAddress.getByName("127.0.0.1") else null
            val ss = ServerSocket(port, 4, addr)
            serverSocket = ss
            _error.value = null
            acceptJob = scope.launch(Dispatchers.IO) {
                while (!ss.isClosed) {
                    try {
                        val sock = ss.accept()
                        sock.tcpNoDelay = true // latency matters for RaceChrono
                        clients.add(sock to sock.getOutputStream())
                        _clientCount.value = clients.size
                    } catch (_: Exception) {
                        break
                    }
                }
            }
        } catch (e: Exception) {
            _error.value = "TCP bind failed: ${e.message}"
        }
    }

    fun broadcast(data: String) {
        if (clients.isEmpty()) return
        val bytes = data.toByteArray(Charsets.US_ASCII)
        val dead = mutableListOf<Pair<Socket, OutputStream>>()
        for (c in clients) {
            try {
                c.second.write(bytes)
                c.second.flush()
            } catch (_: Exception) {
                dead.add(c)
            }
        }
        if (dead.isNotEmpty()) {
            for (c in dead) {
                runCatching { c.first.close() }
                clients.remove(c)
            }
            _clientCount.value = clients.size
        }
    }

    fun stop() {
        acceptJob?.cancel()
        runCatching { serverSocket?.close() }
        serverSocket = null
        for (c in clients) runCatching { c.first.close() }
        clients.clear()
        _clientCount.value = 0
    }
}
