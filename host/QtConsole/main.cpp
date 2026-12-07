// Driver Qualification Console - Qt6 GUI for the STM32 firmware (app.c).
// Same protocol/tests as runner.cpp: @,1,CMD,SEQ,LEN,PAYLOAD,CRC<LF>, CRC-16/CCITT-FALSE.
#include <QApplication>
#include <QComboBox>
#include <QDateTime>
#include <QElapsedTimer>
#include <QFile>
#include <QFrame>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QMap>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSerialPort>
#include <QSerialPortInfo>
#include <QTableWidget>
#include <QTextStream>
#include <QThread>
#include <QVBoxLayout>
#include <atomic>
#include <cmath>

typedef QMap<QString, QString> KV;
struct Reply { bool ok = false; QString err, payload; };

static const QStringList ALL = {
    "host_crc_self_test", "hello", "bad_crc", "truncated_frame", "invalid_length", "invalid_version", "unknown_command",
    "frame_overflow", "ring_overflow", "duplicate_seq", "burst_30", "sequential_throughput", "gpio_led", "button",
    "timer_ticks", "cycle_counts", "adc_dma", "reset_diagnostics", "adc_voltage", "watchdog_reset"
};

// ===================================================================== worker (serial thread)
class Worker : public QObject {
    Q_OBJECT
public:
    std::atomic<bool> stop{false};

signals:
    void log(QString line);
    void connected(bool ok, QString text);
    void result(QString name, QString expect, QString actual, QString category, int ms);
    void finished();

public slots:
    void openPort(QString name) {
        closePort();
        linkLost = false;
        lastIoError.clear();
        lastIoCategory = "ERROR";
        port = new QSerialPort(name, this);
        port->setBaudRate(115200);
        port->setDataBits(QSerialPort::Data8);
        port->setParity(QSerialPort::NoParity);
        port->setStopBits(QSerialPort::OneStop);
        port->setFlowControl(QSerialPort::NoFlowControl);
        connect(port, &QSerialPort::errorOccurred, this, [this](QSerialPort::SerialPortError e) {
            if (e == QSerialPort::ResourceError || e == QSerialPort::DeviceNotFoundError ||
                e == QSerialPort::NotOpenError || e == QSerialPort::ReadError ||
                e == QSerialPort::WriteError) {
                noteLinkLost(port ? port->errorString() : "serial port disappeared");
            }
        });
        if (!port->open(QIODevice::ReadWrite)) {
            emit connected(false, port->errorString());
            delete port; port = nullptr;
            return;
        }
        seqNo = quint32(QDateTime::currentSecsSinceEpoch() % 100000000);   // avoid colliding with board's last seq
        purge();
        Reply r = transact("HELLO", "");
        if (!r.ok) { emit connected(false, "no valid HELLO reply (" + r.err + ")"); closePort(); return; }
        KV st;
        if (query("STATUS", "", st)) build = st["build"];
        lastReset = st.value("reset", "unknown");
        emit connected(true, "build " + build + ", last reset: " + resetLabel(lastReset));
    }

    void closePort() {
        if (port) { port->close(); delete port; port = nullptr; }
    }

    void manual(QString cmd, QString payload) {
        if (!port) { emit log("not connected"); return; }
        const QByteArray payloadBytes = payload.toUtf8();
        if (payloadBytes.size() > 128 || payload.contains(',') || payload.contains('\n') || payload.contains('\r')) {
            emit log("TX rejected: payload must be <=128 UTF-8 bytes and contain no comma or newline");
            return;
        }
        purge();
        quint32 s = ++seqNo;
        QByteArray f = buildFrame(cmd, s, payload);
        emit log("TX  " + QString::fromUtf8(f.trimmed()));
        if (!sendRaw(f)) { emit log("TX failed — " + lastIoCategory + ": " + lastIoError); return; }
        QByteArray line;
        if (!readLine(line, 500)) { emit log("RX  (" + lastIoCategory + ": " + lastIoError + ")"); return; }
        Reply parsed = parseReply(line, cmd, s);
        emit log("RX  " + QString::fromUtf8(line) + (parsed.ok ? "   [valid]" : "   [INVALID: " + parsed.err + "]"));
    }

    void run(QStringList names) {
        stop = false;
        if (!port) { emit log("not connected"); emit finished(); return; }
        bool abortRemaining = false;
        for (const QString &n : ALL) {
            if (!names.contains(n)) continue;
            if (abortRemaining || linkLost || !port) {
                recordStatus(n, "not run", linkLost ? "link lost before this check" : "stopped before this check",
                             linkLost ? "LINK LOST" : "ABORTED", 0);
                continue;
            }
            if (stop) {
                abortRemaining = true;
                recordStatus(n, "not run", "run stopped by operator", "ABORTED", 0);
                continue;
            }
            if      (n == "host_crc_self_test")    tCrcSelfTest();
            else if (n == "hello")                 tHello();
            else if (n == "bad_crc")               tBadCrc();
            else if (n == "truncated_frame")       tTruncated();
            else if (n == "invalid_length")        rejectTest(n, buildFrame("HELLO", ++seqNo, "", 5), "len");
            else if (n == "invalid_version")       rejectTest(n, buildFrame("HELLO", ++seqNo, "", -1, "9"), "ver");
            else if (n == "unknown_command")       rejectTest(n, buildFrame("NOPE", ++seqNo, ""), "unk");
            else if (n == "frame_overflow")        tFrameOverflow();
            else if (n == "ring_overflow")         tRingOverflow();
            else if (n == "duplicate_seq")         tDup();
            else if (n == "burst_30")              tBurst();
            else if (n == "sequential_throughput") tThroughput();
            else if (n == "gpio_led")              tGpio();
            else if (n == "button")                tButton();
            else if (n == "timer_ticks")           tTimer();
            else if (n == "cycle_counts")          tCycles();
            else if (n == "adc_dma")               tAdc();
            else if (n == "watchdog_reset")        tWdg();
            else if (n == "reset_diagnostics")     tResetDiagnostics();
            else if (n == "adc_voltage")           tAdcVoltage();
            if (linkLost || !port) abortRemaining = true;
        }
        emit finished();
    }

private:
    QSerialPort *port = nullptr;
    QByteArray rx;
    quint32 seqNo = 0;
    QString build = "?";
    QString lastReset = "unknown";
    QString lastIoError;
    QString lastIoCategory = "ERROR";
    bool linkLost = false;
    static constexpr int MAX_REPLY_LINE = 256;

    bool supportsV3Diagnostics() const {
        return build == "F401-REG-3" || build == "F401-HAL-3";
    }

    static QString resetLabel(QString cause) {
        cause = cause.trimmed().toUpper();
        if (cause == "BOR" || cause == "BROWNOUT") return "BROWNOUT (BOR)";
        if (cause == "POWER") return "POWER (POR/BOR not distinguished by firmware)";
        if (cause == "POR" || cause == "POR/PDR") return "POWER-ON / POWER-DOWN (POR/PDR)";
        return cause.isEmpty() ? "UNKNOWN" : cause;
    }

    void noteLinkLost(const QString &why) {
        if (linkLost) return;
        linkLost = true;
        lastIoCategory = "LINK LOST";
        lastIoError = why;
        emit log("LINK LOST — " + why + ". Stop the run and reconnect after the board/link is available.");
        emit connected(false, "link lost: " + why);
    }

    bool checkPort() {
        if (!port || !port->isOpen()) {
            noteLinkLost("serial port is closed");
            return false;
        }
        const auto e = port->error();
        if (e == QSerialPort::ResourceError || e == QSerialPort::DeviceNotFoundError ||
            e == QSerialPort::NotOpenError || e == QSerialPort::ReadError ||
            e == QSerialPort::WriteError) {
            noteLinkLost(port->errorString());
            return false;
        }
        return true;
    }

    // ---------- protocol ----------
    static quint16 crc16(const QByteArray &s) {
        quint16 c = 0xFFFF;
        for (char ch : s) {
            c ^= quint16(uchar(ch) << 8);
            for (int i = 0; i < 8; i++) c = (c & 0x8000) ? quint16((c << 1) ^ 0x1021) : quint16(c << 1);
        }
        return c;
    }
    static QByteArray hex4(quint16 v) { return QByteArray::number(v, 16).rightJustified(4, '0').toUpper(); }

    static QByteArray buildFrame(const QString &cmd, quint32 seq, const QString &pl, int lenOv = -1, const QString &ver = "1") {
        const QByteArray payload = pl.toUtf8();
        if (payload.size() > 128 || payload.contains(',') || payload.contains('\n') || payload.contains('\r'))
            return {};
        const int len = lenOv >= 0 ? lenOv : payload.size();
        QByteArray body = (ver + "," + cmd + "," + QString::number(seq) + "," + QString::number(len) + ",").toUtf8();
        body += payload;
        return "@," + body + "," + hex4(crc16(body)) + "\n";
    }

    static Reply parseReply(const QByteArray &line, const QString &cmd, quint32 seq) {
        Reply r;
        if (line.isEmpty() || line.size() > MAX_REPLY_LINE) { r.err = "frame size"; return r; }
        QList<QByteArray> f = line.split(',');
        if (f.size() != 7)                          { r.err = "fields"; return r; }
        if (f[0] != "@" || f[1] != "1")             { r.err = "start/version"; return r; }
        int lc = line.lastIndexOf(',');
        if (f[6] != hex4(crc16(line.mid(2, lc - 2)))) { r.err = "crc"; return r; }
        if (f[2] != (cmd + "_RSP").toUtf8())        { r.err = "cmd"; return r; }
        if (f[3] != QByteArray::number(seq))        { r.err = "seq"; return r; }
        bool lenOk = false;
        const qulonglong declaredLen = f[4].toULongLong(&lenOk, 10);
        if (!lenOk || declaredLen > 128u || declaredLen != (qulonglong)f[5].size()) { r.err = "len"; return r; }
        r.ok = true;
        r.payload = QString::fromUtf8(f[5]);
        return r;
    }

    // ---------- serial ----------
    bool sendRaw(const QByteArray &b) {
        if (!checkPort()) return false;
        QElapsedTimer timer;
        timer.start();
        qint64 offset = 0;
        while (offset < b.size()) {
            if (!checkPort()) return false;
            const qint64 accepted = port->write(b.constData() + offset, b.size() - offset);
            if (accepted < 0) {
                lastIoCategory = "WRITE ERROR";
                lastIoError = port->errorString();
                checkPort();
                return false;
            }
            offset += accepted;
            if (accepted == 0) {
                const int left = 1000 - int(timer.elapsed());
                if (left <= 0) {
                    if (!checkPort()) return false;
                    lastIoCategory = "TIMEOUT";
                    lastIoError = "serial driver accepted no more transmit data";
                    return false;
                }
                /* A 50 ms wait is one polling interval, not the full deadline. */
                port->waitForBytesWritten(qMin(left, 50));
                if (!checkPort()) return false;
            }
        }
        while (port->bytesToWrite() > 0) {
            if (!checkPort()) return false;
            const int left = 1000 - int(timer.elapsed());
            if (left <= 0) {
                if (!checkPort()) return false;
                lastIoCategory = "TIMEOUT";
                lastIoError = "write deadline expired";
                return false;
            }
            /* Keep polling after a quiet interval; fail only at the total deadline. */
            port->waitForBytesWritten(qMin(left, 50));
            if (!checkPort()) return false;
        }
        return true;
    }

    void purge() {
        if (!port || !port->isOpen()) return;
        port->clear(QSerialPort::AllDirections);
        port->readAll();
        rx.clear();
    }

    bool readLine(QByteArray &out, int ms) {
        QElapsedTimer t; t.start();
        for (;;) {
            if (!checkPort()) return false;
            rx += port->readAll();
            int p = rx.indexOf('\n');
            if (p >= 0) { out = rx.left(p); rx.remove(0, p + 1); return true; }
            if (rx.size() > MAX_REPLY_LINE) {
                rx.clear();
                lastIoCategory = "PROTOCOL ERROR";
                lastIoError = "reply exceeded maximum frame size";
                return false;
            }
            int left = ms - int(t.elapsed());
            if (left <= 0) {
                lastIoCategory = "TIMEOUT";
                lastIoError = "no complete reply before deadline";
                return false;
            }
            if (stop) {
                lastIoCategory = "ABORTED";
                lastIoError = "stopped while waiting for reply";
                return false;
            }
            if (!port->waitForReadyRead(qMin(left, 20)) && !checkPort()) return false;
        }
    }

    Reply transact(const QString &cmd, const QString &pl, int ms = 500) {
        lastIoCategory = "ERROR";
        lastIoError.clear();
        purge();
        quint32 s = ++seqNo;
        const QByteArray frame = buildFrame(cmd, s, pl);
        if (frame.isEmpty()) {
            lastIoCategory = "PROTOCOL ERROR";
            lastIoError = "request payload is invalid or too long";
            return {false, lastIoError, {}};
        }
        if (!sendRaw(frame)) return {false, lastIoError, {}};
        QByteArray line;
        Reply r;
        if (!readLine(line, ms)) { r.err = lastIoError; return r; }
        r = parseReply(line, cmd, s);
        if (!r.ok) {
            lastIoCategory = "PROTOCOL ERROR";
            lastIoError = r.err;
        }
        return r;
    }

    static KV kvParse(const QString &pl) {
        KV m;
        for (const QString &t : pl.split(';')) { int p = t.indexOf('='); if (p > 0) m[t.left(p)] = t.mid(p + 1); }
        return m;
    }
    static long num(const KV &m, const char *k) { return m.contains(k) ? m[k].toLong() : -1; }

    bool query(const QString &cmd, const QString &pl, KV &m, QString *raw = nullptr) {
        Reply r = transact(cmd, pl);
        if (!r.ok) return false;
        if (!r.payload.startsWith("OK")) {
            lastIoCategory = "DEVICE ERROR";
            lastIoError = r.payload;
            return false;
        }
        m = kvParse(r.payload);
        if (raw) *raw = r.payload;
        return true;
    }
    bool recovers() { Reply r = transact("HELLO", ""); return r.ok && r.payload == "OK COMPUTER"; }

    static QString q(QString s) { s.replace("\"", "\"\""); return "\"" + s + "\""; }

    void record(const QString &name, const QString &expect, const QString &actual, bool pass, int ms) {
        QString category = pass ? "PASS" : (linkLost ? "LINK LOST" : lastIoCategory);
        if (!pass && (category.isEmpty() || category == "ERROR")) category = "FAIL";
        recordStatus(name, expect, actual, category, ms);
    }

    void recordStatus(const QString &name, const QString &expect, const QString &actual,
                      const QString &category, int ms) {
        quint32 s = seqNo;
        QString snap; KV m;
        if (!linkLost && port && port->isOpen() && !stop && !query("STATS", "", m, &snap)) snap = "n/a";
        else if (linkLost || !port || !port->isOpen()) snap = "unavailable: link lost";
        else if (stop) snap = "unavailable: run stopped";
        QFile f(QCoreApplication::applicationDirPath() + "/results.csv");
        bool fresh = !f.exists() || f.size() == 0;
        if (f.open(QIODevice::Append | QIODevice::Text)) {
            QTextStream o(&f);
            if (fresh) o << "timestamp,build,test,seq,expected,actual,result,elapsed_ms,driver_counters\n";
            o << q(QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss.zzz")) << ',' << q(build) << ',' << q(name) << ','
              << s << ',' << q(expect) << ',' << q(actual) << ',' << q(category) << ',' << ms << ',' << q(snap) << '\n';
        } else {
            emit log("Could not append results.csv: " + f.errorString());
        }
        emit result(name, expect, actual, category, ms);
    }

    // ---------- tests ----------
    void tCrcSelfTest() {
        QElapsedTimer t; t.start();
        const bool pass = crc16(QByteArray("123456789")) == 0x29B1u;
        recordStatus("host_crc_self_test", "CRC-16/CCITT-FALSE('123456789') = 0x29B1",
                     pass ? "0x29B1" : QString("0x%1").arg(crc16(QByteArray("123456789")), 4, 16, QChar('0')).toUpper(),
                     pass ? "PASS" : "ERROR", int(t.elapsed()));
    }

    void tHello() {
        QElapsedTimer t; t.start();
        Reply r = transact("HELLO", "");
        record("hello", "OK COMPUTER", r.ok ? r.payload : r.err, r.ok && r.payload == "OK COMPUTER", int(t.elapsed()));
    }

    void tBadCrc() {
        QByteArray f = buildFrame("HELLO", ++seqNo, "");
        int i = f.size() - 2;
        f[i] = (f[i] == '0') ? '1' : '0';
        rejectTest("bad_crc", f, "crc");
    }

    void tTruncated() {
        rejectTest("truncated_frame", buildFrame("HELLO", ++seqNo, "").left(12), "bad", 400);
    }

    void tFrameOverflow() {
        QElapsedTimer t; t.start();
        if (!supportsV3Diagnostics()) {
            recordStatus("frame_overflow", "new firmware reports separate overflow counters",
                         "firmware build " + build + " does not expose this test", "UNSUPPORTED", int(t.elapsed()));
            return;
        }

        KV before, after;
        if (!query("OVF", "", before)) {
            recordStatus("frame_overflow", "OVF counters available", lastIoError, "UNSUPPORTED", int(t.elapsed()));
            return;
        }

        purge();
        if (!sendRaw("@" + QByteArray(300, 'X') + "\n")) {
            recordStatus("frame_overflow", "oversized frame rejected", lastIoError, lastIoCategory, int(t.elapsed()));
            return;
        }
        QByteArray unexpected;
        const bool gotReply = readLine(unexpected, 250);
        if (!query("OVF", "", after)) {
            recordStatus("frame_overflow", "OVF counters available", lastIoError, lastIoCategory, int(t.elapsed()));
            return;
        }

        const long frameDelta = num(after, "frame_ovf") - num(before, "frame_ovf");
        const long ringDelta = num(after, "ring_ovf") - num(before, "ring_ovf");
        const bool recovered = recovers();
        const bool pass = !gotReply && frameDelta == 1 && ringDelta == 0 && recovered;
        record("frame_overflow", "no reply; frame overflow +1; ring overflow unchanged; recovers",
               QString("reply=%1 frame+%2 ring+%3 recovered=%4")
                   .arg(int(gotReply)).arg(frameDelta).arg(ringDelta).arg(int(recovered)),
               pass, int(t.elapsed()));
    }

    void tRingOverflow() {
        QElapsedTimer t; t.start();
        if (!supportsV3Diagnostics()) {
            recordStatus("ring_overflow", "new firmware provides RXPAUSE and OVF commands",
                         "firmware build " + build + " does not expose this test", "UNSUPPORTED", int(t.elapsed()));
            return;
        }

        KV before, after;
        if (!query("OVF", "", before)) {
            recordStatus("ring_overflow", "Overflow baseline available",
                         "stage=OVF baseline; " + lastIoCategory + ": " + lastIoError,
                         lastIoCategory, int(t.elapsed()));
            return;
        }
        KV statsBefore;
        if (!query("STATS", "", statsBefore)) {
            recordStatus("ring_overflow", "Parser counters available",
                         "stage=STATS baseline; " + lastIoCategory + ": " + lastIoError,
                         lastIoCategory, int(t.elapsed()));
            return;
        }
        Reply pause = transact("RXPAUSE", "200", 1000);
        if (!pause.ok || pause.payload != "OK;paused=200") {
            const QString pauseCategory = lastIoCategory;
            QString detail = pause.ok
                ? "stage=RXPAUSE reply; unexpected payload=" + pause.payload
                : "stage=RXPAUSE reply; " + pauseCategory + ": " + pause.err +
                  "; the 1,200-byte stress burst was not sent";
            QString failureCategory = pause.ok ? "UNSUPPORTED" : pauseCategory;

            if (!pause.ok) {
                KV statsAfter;
                if (query("STATS", "", statsAfter)) {
                    const long dUnknown = num(statsAfter, "unk") - num(statsBefore, "unk");
                    const long dBad = num(statsAfter, "bad") - num(statsBefore, "bad");
                    const long dVersion = num(statsAfter, "ver") - num(statsBefore, "ver");
                    const long dLength = num(statsAfter, "len") - num(statsBefore, "len");
                    const long dCrc = num(statsAfter, "crc") - num(statsBefore, "crc");
                    const long dAccepted = num(statsAfter, "ok") - num(statsBefore, "ok");

                    detail += QString("; parser deltas: unknown=%1 bad=%2 version=%3 length=%4 CRC=%5 accepted=%6")
                                  .arg(dUnknown).arg(dBad).arg(dVersion).arg(dLength).arg(dCrc).arg(dAccepted);

                    if (dUnknown > 0) {
                        detail += "; firmware does not recognize RXPAUSE";
                    } else if (dCrc > 0 || dLength > 0 || dVersion > 0 || dBad > 0) {
                        detail += "; firmware received RXPAUSE but rejected its frame";
                    } else if (dAccepted > 1) {
                        detail += "; firmware accepted RXPAUSE but its reply was not received";
                    } else {
                        detail += "; no evidence that firmware parsed RXPAUSE; check the flashed build and USART receive path";
                    }
                } else {
                    detail += "; follow-up STATS failed: " + lastIoError;
                }
            }

            recordStatus("ring_overflow", "Receive-pause reply received",
                         detail, failureCategory, int(t.elapsed()));
            return;
        }

        // The firmware pauses only its foreground ring-buffer consumer. USART interrupts stay enabled.
        // This raw receive burst is intentionally larger than the 512-byte ring buffer.
        const int burstBytes = 1200;
        if (!sendRaw(QByteArray(burstBytes, 'X'))) {
            recordStatus("ring_overflow", "Transmit stress burst",
                         "stage=1200-byte transmit; " + lastIoCategory + ": " + lastIoError,
                         lastIoCategory, int(t.elapsed()));
            return;
        }
        QThread::msleep(230); // allow the 200 ms foreground pause and queued-byte drain to finish
        if (!query("OVF", "", after)) {
            recordStatus("ring_overflow", "Read counters after burst",
                         "stage=post-burst OVF; " + lastIoCategory + ": " + lastIoError,
                         lastIoCategory, int(t.elapsed()));
            return;
        }

        const long ringDelta = num(after, "ring_ovf") - num(before, "ring_ovf");
        const bool recovered = recovers();
        const bool pass = ringDelta > 0 && recovered;
        record("ring_overflow", QString("ring overflow counter increases; next valid frame recovers after %1-byte burst").arg(burstBytes),
               QString("ring+%1 recovered=%2").arg(ringDelta).arg(int(recovered)), pass, int(t.elapsed()));
    }

    // frame must be rejected: no reply, counter +1, parser recovers
    void rejectTest(const QString &name, const QByteArray &frame, const QString &key, int waitMs = 300) {
        QElapsedTimer t; t.start();
        KV b, a; QByteArray line;
        if (!query("STATS", "", b)) { record(name, "stats", "stats failed", false, 0); return; }
        purge(); sendRaw(frame);
        bool reply = readLine(line, waitMs);
        if (!query("STATS", "", a)) { record(name, "stats", "stats failed", false, int(t.elapsed())); return; }
        long d = num(a, key.toUtf8().constData()) - num(b, key.toUtf8().constData());
        bool rec = recovers();
        record(name, QString("no reply; %1 +1; recovers").arg(key),
               QString("reply=%1 %2+%3 recovered=%4").arg(int(reply)).arg(key).arg(d).arg(int(rec)),
               !reply && d >= 1 && rec, int(t.elapsed()));
    }

    void tDup() {
        QElapsedTimer t; t.start();
        KV b, a; QByteArray line;
        if (!query("STATS", "", b)) { record("duplicate_seq", "stats", "stats failed", false, 0); return; }
        quint32 s = ++seqNo;
        QByteArray f = buildFrame("HELLO", s, "");
        purge(); sendRaw(f);
        bool first = readLine(line, 500) && parseReply(line, "HELLO", s).ok;
        sendRaw(f);                                              // same sequence again
        bool second = readLine(line, 300);
        if (!query("STATS", "", a)) { record("duplicate_seq", "stats", "stats failed", false, int(t.elapsed())); return; }
        long d = num(a, "dup") - num(b, "dup");
        record("duplicate_seq", "1st ok; 2nd no reply; dup +1",
               QString("first=%1 second_reply=%2 dup+%3").arg(int(first)).arg(int(second)).arg(d),
               first && !second && d == 1, int(t.elapsed()));
    }

    void tBurst() {
        const int N = 30;
        QElapsedTimer t; t.start();
        QByteArray all; QList<quint32> ids;
        for (int i = 0; i < N; i++) { quint32 s = ++seqNo; ids << s; all += buildFrame("HELLO", s, ""); }
        purge(); sendRaw(all);
        int ok = 0; QByteArray line;
        for (int i = 0; i < N; i++) {
            if (!readLine(line, 2000)) break;
            if (parseReply(line, "HELLO", ids[i]).ok) ok++;
        }
        record("burst_30", "30/30 replies in order", QString("%1/%2").arg(ok).arg(N), ok == N, int(t.elapsed()));
    }

    void tThroughput() {
        const int N = 200;
        QElapsedTimer t; t.start();
        int ok = 0;
        for (int i = 0; i < N && !stop; i++) { Reply r = transact("HELLO", "", 300); if (r.ok && r.payload == "OK COMPUTER") ok++; }
        double s = t.elapsed() / 1000.0;
        record("sequential_throughput", "200/200 ok", QString("%1/%2, %3 req/s").arg(ok).arg(N).arg(N / s, 0, 'f', 1), ok == N, int(t.elapsed()));
    }

    void tGpio() {
        QElapsedTimer t; t.start();
        KV a, b;
        bool r1 = query("GPIO", "LED=1", a);
        bool r0 = query("GPIO", "LED=0", b);
        bool pass = r1 && r0 && num(a, "LED") == 1 && num(b, "LED") == 0;
        record("gpio_led", "LED reads back 1 then 0",
               QString("on=%1 off=%2 btn=%3").arg(num(a, "LED")).arg(num(b, "LED")).arg(num(b, "BTN")), pass, int(t.elapsed()));
    }

    void tButton() {
        QElapsedTimer t; t.start();
        KV a, b;
        if (!query("BTN", "", a)) { record("button", "reply", "no reply", false, 0); return; }
        emit log(">>> press the blue button within 10 s...");
        bool pressed = false;
        while (t.elapsed() < 10000 && !stop) {
            QThread::msleep(100);
            if (query("BTN", "", b) && num(b, "cnt") > num(a, "cnt")) { pressed = true; break; }
        }
        record("button", "cnt increases on press",
               pressed ? QString("cnt %1->%2 t=%3 ms").arg(num(a, "cnt")).arg(num(b, "cnt")).arg(num(b, "t")) : QString("no press seen"),
               pressed, int(t.elapsed()));
    }

    void tTimer() {
        QElapsedTimer t; t.start();
        KV a, b;
        if (!query("TIM", "", a)) { record("timer_ticks", "reply", "no reply", false, 0); return; }
        QElapsedTimer t1; t1.start();
        QThread::msleep(300);
        if (!query("TIM", "", b)) { record("timer_ticks", "reply", "no reply", false, int(t.elapsed())); return; }
        double el = double(t1.elapsed());
        long d = num(b, "ticks") - num(a, "ticks");
        bool pass = std::fabs(d - el) < el * 0.25 + 5 && num(b, "n") > 0;
        record("timer_ticks", "~1 tick/ms (1 kHz)",
               QString("%1 ticks in %2 ms; cb cycles min/avg/max=%3/%4/%5 @ %6 Hz")
                   .arg(d).arg(el, 0, 'f', 0).arg(num(b, "min")).arg(num(b, "avg")).arg(num(b, "max")).arg(num(b, "cpu")),
               pass, int(t.elapsed()));
    }

    void tCycles() {
        QElapsedTimer t; t.start();
        KV m;
        bool ok = query("CYC", "", m);
        bool pass = ok && num(m, "un") > 0 && num(m, "fn") > 0;
        record("cycle_counts", "uart isr + frame cycles measured",
               ok ? QString("uart isr n=%1 min/avg/max=%2/%3/%4; frame n=%5 min/avg/max=%6/%7/%8")
                        .arg(num(m, "un")).arg(num(m, "umin")).arg(num(m, "uavg")).arg(num(m, "umax"))
                        .arg(num(m, "fn")).arg(num(m, "fmin")).arg(num(m, "favg")).arg(num(m, "fmax"))
                  : QString("no reply"),
               pass, int(t.elapsed()));
    }

    void tAdc() {
        QElapsedTimer t; t.start();
        if (!supportsV3Diagnostics()) {
            recordStatus("adc_dma", "completed DMA half-block snapshot counters",
                         "firmware build " + build + " does not report stable half/full snapshots", "UNSUPPORTED", int(t.elapsed()));
            return;
        }
        KV a, b;
        if (!query("ADC", "", a)) { record("adc_dma", "reply", "no reply", false, 0); return; }
        QThread::msleep(200);
        if (!query("ADC", "", b)) { record("adc_dma", "reply", "no reply", false, int(t.elapsed())); return; }
        const long blocksA = num(a, "half") + num(a, "full");
        const long blocksB = num(b, "half") + num(b, "full");
        const bool pass = num(b, "ready") == 1 && num(b, "ok") == 1 && blocksB > blocksA && num(b, "dma_err") == 0;
        record("adc_dma", "ready snapshot; half/full counts increase; DMA errors=0; ok=1",
               QString("temp_raw=%1 vref_raw=%2 blocks %3->%4 DMA errors=%5 ready=%6")
                   .arg(num(b, "t")).arg(num(b, "v")).arg(blocksA).arg(blocksB)
                   .arg(num(b, "dma_err")).arg(num(b, "ready")),
               pass, int(t.elapsed()));
    }

    void tResetDiagnostics() {
        QElapsedTimer t; t.start();
        KV m;
        if (!query("STATUS", "", m)) {
            record("reset_diagnostics", "separate POR/BOR cause", lastIoError.isEmpty() ? "STATUS unavailable" : lastIoError,
                   false, int(t.elapsed()));
            return;
        }
        const QString cause = m.value("reset", "unknown").trimmed().toUpper();
        if (cause == "BOR" || cause == "BROWNOUT") {
            recordStatus("reset_diagnostics", "BOR-only flag reports brownout; POR/PDR is separate",
                         "Brownout reset reported (BOR); uptime=" + m.value("up", "?"), "BROWNOUT", int(t.elapsed()));
        } else if (cause == "POWER") {
            recordStatus("reset_diagnostics", "BOR-only flag reports brownout; POR/PDR is separate",
                         "Firmware reports POWER only; POR and BOR are currently combined", "UNSUPPORTED", int(t.elapsed()));
        } else if (cause == "POR/PDR" || cause == "POR" || cause == "PIN" || cause == "SOFT" || cause == "IWDG" || cause == "WWDG") {
            recordStatus("reset_diagnostics", "recognized reset cause", resetLabel(cause), "PASS", int(t.elapsed()));
        } else {
            recordStatus("reset_diagnostics", "recognized reset cause", "reset=" + cause, "UNSUPPORTED", int(t.elapsed()));
        }
    }

    void tAdcVoltage() {
        QElapsedTimer t; t.start();
        KV m;
        if (!query("ADC", "", m)) {
            record("adc_voltage", "ADC VREFINT voltage diagnostic", lastIoError.isEmpty() ? "ADC unavailable" : lastIoError,
                   false, int(t.elapsed()));
            return;
        }

        bool valueOk = false;
        qlonglong vddaMv = -1;
        QString basis;
        if (m.contains("vdda_mv")) {
            vddaMv = m.value("vdda_mv").toLongLong(&valueOk);
            basis = "firmware calibrated Vdda";
        } else if (m.contains("vcal")) {
            const qlonglong cal = m.value("vcal").toLongLong(&valueOk);
            const qlonglong raw = m.value("v").toLongLong();
            if (valueOk && cal > 0 && raw > 0) {
                vddaMv = (3300LL * cal + raw / 2) / raw;
                valueOk = true;
                basis = "factory VREFINT calibration";
            } else valueOk = false;
        } else {
            const qlonglong raw = m.value("v").toLongLong(&valueOk);
            if (valueOk && raw > 0) {
                /* Typical 1.21 V VREFINT gives an indicative, uncalibrated estimate. */
                vddaMv = (1210LL * 4095LL + raw / 2) / raw;
                basis = "nominal 1.21 V reference; approximate only";
            } else valueOk = false;
        }

        if (!valueOk || vddaMv <= 0) {
            recordStatus("adc_voltage", "valid VREFINT sample", "invalid raw VREFINT=" + m.value("v", "missing"),
                         "ERROR", int(t.elapsed()));
            return;
        }

        QString detail = QString("Vdda estimate %1 mV (%2); VREFINT raw=%3")
                             .arg(vddaMv).arg(basis).arg(m.value("v", "?"));
        const QString pvd = m.value("pvd", "").trimmed().toUpper();
        if (!pvd.isEmpty()) detail += "; PVD=" + pvd;
        if (vddaMv < 3000 || vddaMv > 3600) {
            recordStatus("adc_voltage", "diagnostic estimate within 3000–3600 mV", detail,
                         "WARN", int(t.elapsed()));
        } else if (basis.startsWith("nominal")) {
            recordStatus("adc_voltage", "estimate only; firmware calibration preferred", detail,
                         "INFO", int(t.elapsed()));
        } else {
            recordStatus("adc_voltage", "calibrated estimate within 3000–3600 mV", detail,
                         "PASS", int(t.elapsed()));
        }
    }

    void tWdg() {
        QElapsedTimer t; t.start();
        KV before;
        if (!query("STATUS", "", before)) { record("watchdog_reset", "status", "no reply", false, 0); return; }
        long upBefore = num(before, "up");
        Reply r = transact("WDG", "STOP");
        if (!r.ok || r.payload != "OK;stopping") { record("watchdog_reset", "OK;stopping", r.ok ? r.payload : r.err, false, int(t.elapsed())); return; }
        bool pass = false; QString cause = "none"; long up = -1;
        while (t.elapsed() < 12000 && !stop) {
            QThread::msleep(100);
            Reply s = transact("STATUS", "", 300);
            if (!s.ok) continue;
            KV k = kvParse(s.payload);
            cause = k["reset"]; up = num(k, "up");
            if (cause == "IWDG" && up < upBefore) { pass = true; break; }   // fresh reset: uptime restarted
        }
        record("watchdog_reset", "board resets, answers again, reset=IWDG, uptime restarted",
               QString("reset=%1 up=%2 (was %3), recovered in %4 ms").arg(cause).arg(up).arg(upBefore).arg(t.elapsed()),
               pass, int(t.elapsed()));
    }
};

// ===================================================================== main window
class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    MainWindow() {
        setWindowTitle("STM32 Driver Qualification Console");
        resize(1240, 840);
        setMinimumSize(980, 680);
        qApp->setStyle("Fusion");
        qApp->setStyleSheet(R"(
            QWidget { color:#1d2b3f; font-family:"Segoe UI",Arial; font-size:13px; }
            QMainWindow, QWidget#page { background:#f3f6fb; }
            QFrame#card { background:#ffffff; border:1px solid #e3e9f2; border-radius:12px; }
            QLabel#brand { background:#e7f0ff; color:#2868c7; border-radius:12px; font-size:15px; font-weight:800; }
            QLabel#appTitle { color:#15253b; font-size:22px; font-weight:700; }
            QLabel#subtitle { color:#8190a4; font-size:11px; }
            QLabel#statusLabel { background:#eef1f5; color:#667488; border-radius:9px; padding:7px 12px; font-size:11px; font-weight:700; }
            QLabel#statusLabel[connected="true"] { background:#e6f6ed; color:#187548; }
            QLabel#statusLabel[connected="lost"] { background:#fff0ee; color:#a94442; }
            QLabel#summary { color:#63738a; font-size:12px; font-weight:600; }
            QComboBox,QLineEdit { background:#fbfcfe; border:1px solid #dce4ef; border-radius:7px; padding:8px 10px; min-height:17px; }
            QComboBox:hover,QLineEdit:hover { border-color:#b7c9e3; }
            QComboBox:focus,QLineEdit:focus { border:1px solid #4d83d5; background:#ffffff; }
            QPushButton { border:1px solid #dce4ef; border-radius:7px; background:#ffffff; padding:8px 12px; color:#34445c; font-weight:600; }
            QPushButton:hover { background:#f3f7fc; border-color:#bdcbe0; }
            QPushButton:disabled { color:#aab4c2; background:#f5f7fa; border-color:#e7ebf1; }
            QPushButton#primary { background:#2868c7; color:white; border-color:#2868c7; }
            QPushButton#primary:hover { background:#1e59b0; }
            QPushButton#stop { color:#a94442; border-color:#f0d1cf; background:#fffafa; }
            QTableWidget { background:white; border:0; gridline-color:#edf1f6; alternate-background-color:#fafbfd; selection-background-color:#edf4ff; selection-color:#1d2b3f; outline:0; }
            QHeaderView::section { background:#f7f9fc; color:#7a879a; border:0; border-bottom:1px solid #e5eaf1; padding:9px 7px; font-size:10px; font-weight:700; }
            QTableWidget::item { border-bottom:1px solid #f0f3f7; padding:4px; }
            QPlainTextEdit { background:#f9fbfd; border:1px solid #e6ebf2; border-radius:8px; padding:7px; color:#40516a; font-family:Consolas,"Cascadia Mono",monospace; font-size:11px; }
        )");

        worker = new Worker;
        worker->moveToThread(&thread);
        connect(this, &MainWindow::reqOpen,   worker, &Worker::openPort);
        connect(this, &MainWindow::reqClose,  worker, &Worker::closePort);
        connect(this, &MainWindow::reqRun,    worker, &Worker::run);
        connect(this, &MainWindow::reqManual, worker, &Worker::manual);
        connect(worker, &Worker::log,       this, &MainWindow::appendLog);
        connect(worker, &Worker::connected, this, &MainWindow::onConnected);
        connect(worker, &Worker::result,    this, &MainWindow::onResult);
        connect(worker, &Worker::finished,  this, &MainWindow::onFinished);
        thread.start();

        // --- connection row
        portBox = new QComboBox;
        auto *refresh = new QPushButton("Refresh");
        connectBtn = new QPushButton("Connect");
        status = new QLabel("not connected");
        auto *top = new QHBoxLayout;
        top->addWidget(new QLabel("Port:"));
        top->addWidget(portBox, 1);
        top->addWidget(refresh);
        top->addWidget(connectBtn);
        top->addWidget(status, 3);

        status->setObjectName("statusLabel");

        auto *brand = new QLabel("DQ");
        brand->setObjectName("brand");
        brand->setAlignment(Qt::AlignCenter);
        brand->setFixedSize(44, 44);
        auto *appTitle = new QLabel("Driver Qualification Console");
        appTitle->setObjectName("appTitle");
        auto *subtitle = new QLabel("STM32F401RE  ·  Hardware-in-the-loop test bench");
        subtitle->setObjectName("subtitle");
        auto *brandText = new QVBoxLayout;
        brandText->setSpacing(2);
        brandText->addWidget(appTitle);
        brandText->addWidget(subtitle);
        auto *header = new QHBoxLayout;
        header->setSpacing(13);
        header->addWidget(brand);
        header->addLayout(brandText);
        header->addStretch(1);
        auto *linkNote = new QLabel("USART2  ·  115200 baud  ·  CRC-16");
        linkNote->setStyleSheet("color:#8190a4; font-size:11px;");
        header->addWidget(linkNote);

        // --- test table
        table = new QTableWidget(ALL.size(), 5);
        table->setHorizontalHeaderLabels({"Test", "Expected", "Actual", "Result", "ms"});
        table->verticalHeader()->hide();
        table->setEditTriggers(QAbstractItemView::NoEditTriggers);
        table->setSelectionMode(QAbstractItemView::NoSelection);
        table->setFocusPolicy(Qt::NoFocus);
        table->setShowGrid(false);
        table->setAlternatingRowColors(true);
        table->verticalHeader()->setDefaultSectionSize(31);
        table->horizontalHeader()->setHighlightSections(false);
        for (int r = 0; r < ALL.size(); r++) {
            QString display = ALL[r];
            display.replace('_', ' ');
            display[0] = display[0].toUpper();
            auto *it = new QTableWidgetItem(display);
            it->setFlags(it->flags() | Qt::ItemIsUserCheckable);
            it->setCheckState(ALL[r] == "button" ? Qt::Unchecked : Qt::Checked);   // button needs a human
            it->setData(Qt::UserRole, ALL[r]);
            table->setItem(r, 0, it);
        }
        table->setColumnWidth(0, 170);
        table->setColumnWidth(1, 190);
        table->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Stretch);
        table->setColumnWidth(3, 70);
        table->setColumnWidth(4, 60);

        runBtn = new QPushButton("Run selected");
        runBtn->setObjectName("primary");
        stopBtn = new QPushButton("Stop");
        stopBtn->setObjectName("stop");
        auto *allBtn = new QPushButton("Select all");
        auto *noneBtn = new QPushButton("Select none");
        summary = new QLabel;
        summary->setObjectName("summary");
        runBtn->setEnabled(false);
        stopBtn->setEnabled(false);
        auto *btns = new QHBoxLayout;
        btns->addWidget(runBtn);
        btns->addWidget(stopBtn);
        btns->addWidget(allBtn);
        btns->addWidget(noneBtn);
        btns->addStretch(1);
        btns->addWidget(summary);

        // --- manual command row
        cmdBox = new QComboBox;
        cmdBox->addItems({"HELLO", "STATUS", "STATS", "GPIO", "BTN", "TIM", "CYC", "ADC", "WDG"});
        payloadEdit = new QLineEdit;
        payloadEdit->setPlaceholderText("payload, e.g. LED=1   (GPIO: LED=1 LED=0 LED? BTN?   WDG: STOP)");
        sendBtn = new QPushButton("Send");
        sendBtn->setEnabled(false);
        auto *man = new QHBoxLayout;
        man->addWidget(new QLabel("Manual:"));
        man->addWidget(cmdBox);
        man->addWidget(payloadEdit, 1);
        man->addWidget(sendBtn);

        logView = new QPlainTextEdit;
        logView->setReadOnly(true);
        logView->setMaximumBlockCount(5000);
        logView->setFont(QFont("Consolas", 9));

        auto *lay = new QVBoxLayout;
        lay->setContentsMargins(24, 20, 24, 22);
        lay->setSpacing(14);
        lay->addLayout(header);
        lay->addLayout(top);
        auto *tableCard = new QFrame;
        tableCard->setObjectName("card");
        auto *tableCardLayout = new QVBoxLayout(tableCard);
        tableCardLayout->setContentsMargins(10, 10, 10, 10);
        tableCardLayout->addWidget(table);
        lay->addWidget(tableCard, 3);
        lay->addLayout(btns);
        lay->addLayout(man);
        lay->addWidget(logView, 2);
        auto *w = new QWidget;
        w->setObjectName("page");
        w->setLayout(lay);
        setCentralWidget(w);

        connect(refresh, &QPushButton::clicked, this, &MainWindow::refreshPorts);
        connect(connectBtn, &QPushButton::clicked, this, &MainWindow::toggleConnect);
        connect(runBtn, &QPushButton::clicked, this, &MainWindow::startRun);
        connect(stopBtn, &QPushButton::clicked, this, [this] { worker->stop = true; });
        connect(allBtn, &QPushButton::clicked, this, [this] { setChecks(Qt::Checked); });
        connect(noneBtn, &QPushButton::clicked, this, [this] { setChecks(Qt::Unchecked); });
        connect(sendBtn, &QPushButton::clicked, this, &MainWindow::sendManual);
        connect(payloadEdit, &QLineEdit::returnPressed, this, &MainWindow::sendManual);

        refreshPorts();
        appendLog("Console ready. Test results are appended to results.csv next to this program.");
    }

    ~MainWindow() override {
        worker->stop = true;
        QMetaObject::invokeMethod(worker, "closePort", Qt::BlockingQueuedConnection);
        thread.quit();
        thread.wait();
        delete worker;
    }

signals:
    void reqOpen(QString);
    void reqClose();
    void reqRun(QStringList);
    void reqManual(QString, QString);

private slots:
    void appendLog(QString s) { logView->appendPlainText(QDateTime::currentDateTime().toString("HH:mm:ss.zzz  ") + s); }

    void refreshPorts() {
        portBox->clear();
        for (const QSerialPortInfo &i : QSerialPortInfo::availablePorts())
            portBox->addItem(i.portName() + "  -  " + i.description(), i.portName());
    }

    void toggleConnect() {
        if (isConnected) {
            emit reqClose();
            isConnected = false;
            connectBtn->setText("Connect");
            status->setText("DISCONNECTED");
            status->setProperty("connected", false);
            status->style()->unpolish(status);
            status->style()->polish(status);
            runBtn->setEnabled(false);
            sendBtn->setEnabled(false);
            return;
        }
        if (portBox->currentIndex() < 0) { status->setText("no port selected"); return; }
        status->setText("CONNECTING…");
        connectBtn->setEnabled(false);
        emit reqOpen(portBox->currentData().toString());
    }

    void onConnected(bool ok, QString text) {
        connectBtn->setEnabled(true);
        isConnected = ok;
        const bool lost = !ok && text.startsWith("link lost", Qt::CaseInsensitive);
        status->setText(ok ? "CONNECTED" : (lost ? "LINK LOST" : "CONNECTION FAILED"));
        status->setProperty("connected", ok ? "true" : (lost ? "lost" : "false"));
        status->setToolTip(text);
        status->style()->unpolish(status);
        status->style()->polish(status);
        connectBtn->setText(ok ? "Disconnect" : "Connect");
        runBtn->setEnabled(ok);
        sendBtn->setEnabled(ok);
        appendLog(ok ? "Connected — " + text : (lost ? "Link lost — " + text : "Connection failed — " + text));
    }

    void startRun() {
        QStringList names;
        for (int r = 0; r < ALL.size(); r++) {
            if (table->item(r, 0)->checkState() == Qt::Checked) {
                names << ALL[r];
                for (int c = 1; c < 5; c++) table->setItem(r, c, new QTableWidgetItem);   // clear old results
            }
        }
        if (names.isEmpty()) return;
        summary->clear();
        runBtn->setEnabled(false);
        stopBtn->setEnabled(true);
        worker->stop = false;
        emit reqRun(names);
    }

    void onResult(QString name, QString expect, QString actual, QString category, int ms) {
        int r = ALL.indexOf(name);
        if (r < 0) return;
        table->setItem(r, 1, new QTableWidgetItem(expect));
        table->setItem(r, 2, new QTableWidgetItem(actual));
        auto *res = new QTableWidgetItem(category);
        QColor color("#eef3f8");
        QColor ink("#53647a");
        if (category == "PASS") { color = QColor("#e5f5eb"); ink = QColor("#187548"); }
        else if (category == "FAIL" || category == "ERROR" || category == "PROTOCOL ERROR" ||
                 category == "DEVICE ERROR" || category == "TIMEOUT" || category == "WRITE ERROR" ||
                 category == "LINK LOST") {
            color = QColor("#fff0ee"); ink = QColor("#a94442");
        } else if (category == "BROWNOUT" || category == "WARN" || category == "RESET") {
            color = QColor("#fff3df"); ink = QColor("#8b5b00");
        } else if (category == "INFO") { color = QColor("#eaf2ff"); ink = QColor("#285da8"); }
        res->setBackground(color);
        res->setForeground(ink);
        res->setTextAlignment(Qt::AlignCenter);
        res->setFont(QFont("Segoe UI", 9, QFont::Bold));
        table->setItem(r, 3, res);
        table->setItem(r, 4, new QTableWidgetItem(QString::number(ms) + " ms"));
        appendLog(QString("[%1] %2  %3").arg(category, name, actual));
    }

    void onFinished() {
        int pass = 0, fail = 0, other = 0;
        for (int r = 0; r < ALL.size(); r++) {
            QTableWidgetItem *it = table->item(r, 3);
            if (!it) continue;
            if (it->text() == "PASS") pass++;
            else if (it->text() == "FAIL" || it->text() == "ERROR" ||
                     it->text() == "PROTOCOL ERROR" || it->text() == "DEVICE ERROR" ||
                     it->text() == "TIMEOUT" || it->text() == "WRITE ERROR" ||
                     it->text() == "LINK LOST") fail++;
            else other++;
        }
        summary->setText(QString("Run complete    %1 passed   ·   %2 failed   ·   %3 diagnostic / skipped")
                             .arg(pass).arg(fail).arg(other));
        runBtn->setEnabled(isConnected);
        stopBtn->setEnabled(false);
    }

    void sendManual() {
        if (!isConnected) return;
        emit reqManual(cmdBox->currentText(), payloadEdit->text());
    }

private:
    void setChecks(Qt::CheckState s) { for (int r = 0; r < ALL.size(); r++) table->item(r, 0)->setCheckState(s); }

    QThread thread;
    Worker *worker = nullptr;
    bool isConnected = false;
    QComboBox *portBox, *cmdBox;
    QPushButton *connectBtn, *runBtn, *stopBtn, *sendBtn;
    QLabel *status, *summary;
    QTableWidget *table;
    QPlainTextEdit *logView;
    QLineEdit *payloadEdit;
};

int main(int argc, char **argv) {
    QApplication app(argc, argv);
    MainWindow w;
    w.show();
    return app.exec();
}

#include "main.moc"
