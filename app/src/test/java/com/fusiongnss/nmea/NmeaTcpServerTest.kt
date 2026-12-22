package com.fusiongnss.nmea

import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import org.junit.After
import org.junit.Assert.*
import org.junit.Test
import java.io.BufferedReader
import java.net.InetSocketAddress
import java.net.ServerSocket
import java.net.Socket
import java.util.concurrent.atomic.AtomicReference
import kotlin.concurrent.thread

class NmeaTcpServerTest {
    private val scope = CoroutineScope(SupervisorJob())
    private val server = NmeaTcpServer(scope)
    private val sockets = mutableListOf<Socket>()
    private val port = ServerSocket(0).use { it.localPort }

    @After fun tearDown() {
        sockets.forEach { runCatching { it.close() } }
        server.stop()
        scope.cancel()
    }

    private fun startServer() {
        server.start(true, port)
        assertNull(server.error.value)
    }

    private fun connect(receiveBuffer: Int = 0): Socket {
        val s = Socket()
        sockets.add(s)
        if (receiveBuffer > 0) s.receiveBufferSize = receiveBuffer
        s.soTimeout = 5000
        s.connect(InetSocketAddress("127.0.0.1", port), 2000)
        return s
    }

    private fun awaitClients(n: Int, whileWaiting: () -> Unit = {}) {
        val deadline = System.nanoTime() + 5_000_000_000L
        while (server.clientCount.value != n) {
            assertTrue("clientCount=${server.clientCount.value}, expected $n", System.nanoTime() < deadline)
            whileWaiting()
            Thread.sleep(10)
        }
    }

    private fun Socket.reader(): BufferedReader = getInputStream().bufferedReader(Charsets.US_ASCII)

    @Test fun clientReceivesCompleteBatches() {
        startServer()
        val input = connect().reader()
        awaitClients(1)
        repeat(20) {
            server.broadcast("A$it\r\nB$it\r\n")
            assertEquals("A$it", input.readLine())
            assertEquals("B$it", input.readLine())
        }
    }

    @Test fun stalledClientBlocksNeitherBroadcastNorOthers() {
        startServer()
        connect(receiveBuffer = 4096) // never reads
        awaitClients(1)
        val input = connect().reader()
        awaitClients(2)

        val payload = "x".repeat(8000)
        val failure = AtomicReference<Throwable?>()
        val reader = thread {
            runCatching {
                while (true) {
                    val line = input.readLine() ?: error("closed early")
                    if (line == "END") break
                    // drops are allowed, torn batches are not
                    assertTrue("torn batch", line.length == 8006 && line.startsWith("S") && line.endsWith(payload))
                }
            }.onFailure { failure.set(it) }
        }

        val start = System.nanoTime()
        repeat(500) { server.broadcast("S%05d%s\r\n".format(it, payload)) }
        server.broadcast("END\r\n") // newest, so never dropped
        assertTrue("broadcast blocked", System.nanoTime() - start < 3_000_000_000L)

        reader.join(10_000)
        assertFalse("reading client starved", reader.isAlive)
        failure.get()?.let { throw AssertionError(it) }
    }

    @Test fun disconnectedClientIsRemoved() {
        startServer()
        val c = connect()
        awaitClients(1)
        c.setSoLinger(true, 0) // reset on close
        c.close()
        awaitClients(0) { server.broadcast("x\r\n") }
    }

    @Test fun restartOnSamePort() {
        startServer()
        val first = connect()
        awaitClients(1)
        server.stop()
        assertEquals(0, server.clientCount.value)
        assertEquals(-1, runCatching { first.getInputStream().read() }.getOrDefault(-1))

        startServer()
        val input = connect().reader()
        awaitClients(1)
        server.broadcast("again\r\n")
        assertEquals("again", input.readLine())
    }
}
