#include "gsusb_connection.h"

#include <QDateTime>
#include <QtEndian>
#include <QDebug>
#include <QTimer>
#include <cstring>
#include "canbus.h"

#ifdef HAVE_LIBUSB
#include <libusb.h>
#endif

/*
 * gs_usb (candleLight) vendor protocol, as used by Linux's gs_usb driver and Innomaker's InnoMakerUsb2CanLib:
 *   control requests (vendor, to interface 0; wIndex = channel except HOST_FORMAT):
 *     0 HOST_FORMAT  out  data u32le 0x0000BEEF (little-endian host)
 *     1 BITTIMING    out  data 5 x u32le: prop_seg, phase_seg1, phase_seg2, sjw, brp
 *     2 MODE         out  data 2 x u32le: mode (0 reset, 1 start), flags (1 listen-only, 2 loopback)
 *     4 BT_CONST     in   40 bytes: feature, fclk_can, tseg1_min, tseg1_max, tseg2_min, tseg2_max,
 *                          sjw_max, brp_min, brp_max, brp_inc (all u32le)
 *     5 DEVICE_CONFIG in  12 bytes: reserved x3, icount (channels - 1), sw_version, hw_version
 *   bulk: OUT 0x02 and IN 0x81, 20-byte host frames:
 *     u32 echo_id (0xFFFFFFFF on received frames), u32 can_id (0x80000000 extended, 0x40000000 RTR,
 *     0x20000000 error), u8 dlc, u8 channel, u8 flags, u8 reserved, u8 data[8], u32 timestamp
 */
namespace {
constexpr quint8  BREQ_HOST_FORMAT = 0;
constexpr quint8  BREQ_BITTIMING   = 1;
constexpr quint8  BREQ_MODE        = 2;
constexpr quint8  BREQ_BT_CONST    = 4;
constexpr quint8  BREQ_DEVICE_CFG  = 5;
constexpr quint32 MODE_RESET       = 0;
constexpr quint32 MODE_START       = 1;
constexpr quint32 FLAG_LISTEN_ONLY = 1u << 0;
constexpr quint32 CAN_EFF_FLAG     = 0x80000000u;
constexpr quint32 CAN_RTR_FLAG     = 0x40000000u;
constexpr quint32 CAN_ERR_FLAG     = 0x20000000u;
constexpr quint32 ECHO_RX          = 0xFFFFFFFFu;
constexpr int     FRAME_SIZE       = 20;
constexpr int     BT_CONST_SIZE    = 40;
constexpr unsigned char EP_BULK_OUT = 0x02;
constexpr unsigned char EP_BULK_IN  = 0x81;
constexpr unsigned int  CTRL_TIMEOUT_MS = 500;
}

GsUsbConnection::GsUsbConnection(QString serialNumber, int busSpeed, bool listenOnly) :
    CANConnection(serialNumber, "GS_USB", CANCon::GSUSB, 0, busSpeed, false, 0, 2, 4000, true),
    mSerial(serialNumber),
    mBusSpeed(busSpeed),
    mNumChannels(2)
#ifdef HAVE_LIBUSB
    , mContext(nullptr), mHandle(nullptr), mPollTimer(nullptr)
#endif
{
    //Channel 0 shows the bitrate chosen in the dialog straight away, before the adapter is started
    CANBus bus0;
    bus0.setSpeed(mBusSpeed);
    bus0.setActive(true);
    bus0.setListenOnly(listenOnly);
    setBusConfig(0, bus0);
    qDebug() << "GsUsbConnection()";
}

GsUsbConnection::~GsUsbConnection()
{
    stop();
}

bool GsUsbConnection::isAvailable()
{
#ifdef HAVE_LIBUSB
    return true;
#else
    return false;
#endif
}

#ifdef HAVE_LIBUSB

namespace {

QString serialNumberOf(libusb_device_handle *handle, const libusb_device_descriptor &desc)
{
    unsigned char serial[128] = {0};
    int len = libusb_get_string_descriptor_ascii(handle, desc.iSerialNumber, serial, sizeof(serial) - 1);
    return len > 0 ? QString::fromLatin1(reinterpret_cast<const char *>(serial), len) : QString();
}

}

QStringList GsUsbConnection::availableDevices()
{
    QStringList serials;
    libusb_context *ctx = nullptr;
    if (libusb_init(&ctx) != 0) return serials;

    libusb_device **list = nullptr;
    ssize_t count = libusb_get_device_list(ctx, &list);
    for (ssize_t i = 0; i < count; ++i) {
        libusb_device_descriptor desc;
        if (libusb_get_device_descriptor(list[i], &desc) != 0) continue;
        if (desc.idVendor != USB_VID || desc.idProduct != USB_PID) continue;
        libusb_device_handle *handle = nullptr;
        if (libusb_open(list[i], &handle) != 0) continue;
        serials << serialNumberOf(handle, desc);
        libusb_close(handle);
    }
    if (count >= 0) libusb_free_device_list(list, 1);
    libusb_exit(ctx);
    return serials;
}

bool GsUsbConnection::openDevice()
{
    if (mHandle) return true;
    if (libusb_init(&mContext) != 0) {
        mContext = nullptr;
        return false;
    }

    libusb_device **list = nullptr;
    ssize_t count = libusb_get_device_list(mContext, &list);
    for (ssize_t i = 0; i < count && !mHandle; ++i) {
        libusb_device_descriptor desc;
        if (libusb_get_device_descriptor(list[i], &desc) != 0) continue;
        if (desc.idVendor != USB_VID || desc.idProduct != USB_PID) continue;
        libusb_device_handle *handle = nullptr;
        if (libusb_open(list[i], &handle) != 0) continue;
        if (mSerial.isEmpty() || serialNumberOf(handle, desc) == mSerial) {
            mHandle = handle;
        } else {
            libusb_close(handle);
        }
    }
    if (count >= 0) libusb_free_device_list(list, 1);

    if (!mHandle) {
        libusb_exit(mContext);
        mContext = nullptr;
        return false;
    }

    libusb_set_auto_detach_kernel_driver(mHandle, 1); //Linux; harmless elsewhere
    if (libusb_claim_interface(mHandle, 0) != 0) {
        libusb_close(mHandle);
        mHandle = nullptr;
        libusb_exit(mContext);
        mContext = nullptr;
        return false;
    }

    //Tell the device we are little-endian. The reply is not used.
    unsigned char hostFormat[4];
    qToLittleEndian<quint32>(0x0000BEEFu, hostFormat);
    libusb_control_transfer(mHandle, LIBUSB_ENDPOINT_OUT | LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_INTERFACE,
                            BREQ_HOST_FORMAT, 0, 0, hostFormat, sizeof(hostFormat), CTRL_TIMEOUT_MS);

    //Number of channels: icount + 1 (the X2 has two).
    unsigned char cfg[12] = {0};
    int rc = libusb_control_transfer(mHandle, LIBUSB_ENDPOINT_IN | LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_INTERFACE,
                                     BREQ_DEVICE_CFG, 0, 0, cfg, sizeof(cfg), CTRL_TIMEOUT_MS);
    if (rc >= 4) mNumChannels = cfg[3] + 1;
    return true;
}

void GsUsbConnection::closeDevice()
{
    if (mHandle) {
        libusb_release_interface(mHandle, 0);
        libusb_close(mHandle);
        mHandle = nullptr;
    }
    if (mContext) {
        libusb_exit(mContext);
        mContext = nullptr;
    }
}

bool GsUsbConnection::readBtConst(int channel, BtConst &out)
{
    unsigned char buf[BT_CONST_SIZE] = {0};
    int rc = libusb_control_transfer(mHandle, LIBUSB_ENDPOINT_IN | LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_INTERFACE,
                                     BREQ_BT_CONST, 0, static_cast<quint16>(channel), buf, sizeof(buf), CTRL_TIMEOUT_MS);
    if (rc < BT_CONST_SIZE) return false;
    out.feature   = qFromLittleEndian<quint32>(buf + 0);
    out.fclk      = qFromLittleEndian<quint32>(buf + 4);
    out.tseg1Min  = qFromLittleEndian<quint32>(buf + 8);
    out.tseg1Max  = qFromLittleEndian<quint32>(buf + 12);
    out.tseg2Min  = qFromLittleEndian<quint32>(buf + 16);
    out.tseg2Max  = qFromLittleEndian<quint32>(buf + 20);
    out.sjwMax    = qFromLittleEndian<quint32>(buf + 24);
    out.brpMin    = qFromLittleEndian<quint32>(buf + 28);
    out.brpMax    = qFromLittleEndian<quint32>(buf + 32);
    out.brpInc    = qFromLittleEndian<quint32>(buf + 36);
    return true;
}

bool GsUsbConnection::startChannel(int channel, const CANBus &bus)
{
    if (!mHandle || bus.getSpeed() <= 0) return false;

    BtConst limits;
    if (!readBtConst(channel, limits)) {
        emit debugOutput(QString("gs_usb: can't read BT_CONST for channel %1").arg(channel));
        return false;
    }
    BitTiming timing;
    if (!computeBitTiming(static_cast<quint32>(bus.getSpeed()), limits, timing)) {
        emit error(QString("gs_usb: no bit timing for %1 bps on channel %2").arg(bus.getSpeed()).arg(channel));
        return false;
    }

    //Reset, then set the bit timing, then start (the order the Linux driver uses).
    stopChannel(channel);

    unsigned char bt[20];
    qToLittleEndian<quint32>(timing.propSeg,   bt + 0);
    qToLittleEndian<quint32>(timing.phaseSeg1, bt + 4);
    qToLittleEndian<quint32>(timing.phaseSeg2, bt + 8);
    qToLittleEndian<quint32>(timing.sjw,       bt + 12);
    qToLittleEndian<quint32>(timing.brp,       bt + 16);
    if (libusb_control_transfer(mHandle, LIBUSB_ENDPOINT_OUT | LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_INTERFACE,
                                BREQ_BITTIMING, 0, static_cast<quint16>(channel), bt, sizeof(bt), CTRL_TIMEOUT_MS) < 0) {
        emit error(QString("gs_usb: can't set bit timing on channel %1").arg(channel));
        return false;
    }

    unsigned char mode[8];
    qToLittleEndian<quint32>(MODE_START, mode + 0);
    qToLittleEndian<quint32>(bus.isListenOnly() ? FLAG_LISTEN_ONLY : 0u, mode + 4);
    if (libusb_control_transfer(mHandle, LIBUSB_ENDPOINT_OUT | LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_INTERFACE,
                                BREQ_MODE, 0, static_cast<quint16>(channel), mode, sizeof(mode), CTRL_TIMEOUT_MS) < 0) {
        emit error(QString("gs_usb: can't start channel %1").arg(channel));
        return false;
    }
    return true;
}

bool GsUsbConnection::stopChannel(int channel)
{
    if (!mHandle) return false;
    unsigned char mode[8] = {0};
    qToLittleEndian<quint32>(MODE_RESET, mode + 0);
    return libusb_control_transfer(mHandle, LIBUSB_ENDPOINT_OUT | LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_INTERFACE,
                                   BREQ_MODE, 0, static_cast<quint16>(channel), mode, sizeof(mode), CTRL_TIMEOUT_MS) >= 0;
}

void GsUsbConnection::shutdownAfterError(const QString &reason)
{
    emit error(reason);
    if (mPollTimer) mPollTimer->stop();
    closeDevice();
    setStatus(CANCon::NOT_CONNECTED);
    CANConStatus stats;
    stats.conStatus = CANCon::NOT_CONNECTED;
    stats.numHardwareBuses = 0;
    emit status(stats);
}

void GsUsbConnection::piStarted()
{
    if (!openDevice()) {
        emit error(QString("gs_usb: no USB2CAN adapter found%1 (is the WinUSB driver installed?)")
                       .arg(mSerial.isEmpty() ? QString() : QString(" with serial %1").arg(mSerial)));
        return;
    }

    //Channel 0 gets the bitrate chosen in the connection dialog unless bus settings were already made.
    if (!isConfigured(0)) {
        CANBus bus0;
        bus0.setSpeed(mBusSpeed);
        bus0.setActive(true);
        setBusConfig(0, bus0);
    }
    //Start each channel that has been configured and is active.
    for (int ch = 0; ch < mNumChannels; ++ch) {
        CANBus bus;
        if (isConfigured(ch) && getBusConfig(ch, bus) && bus.isActive()) {
            startChannel(ch, bus);
        }
    }

    mPollTimer = new QTimer(this);
    connect(mPollTimer, &QTimer::timeout, this, &GsUsbConnection::pollUsb);
    mPollTimer->start(1);

    setStatus(CANCon::CONNECTED);
    CANConStatus stats;
    stats.conStatus = CANCon::CONNECTED;
    stats.numHardwareBuses = mNumChannels;
    emit status(stats);
}

void GsUsbConnection::piStop()
{
    if (mPollTimer) mPollTimer->stop();
    if (mHandle) {
        for (int ch = 0; ch < mNumChannels; ++ch) stopChannel(ch);
    }
    closeDevice();
    setStatus(CANCon::NOT_CONNECTED);
    CANConStatus stats;
    stats.conStatus = CANCon::NOT_CONNECTED;
    stats.numHardwareBuses = 0;
    emit status(stats);
}

void GsUsbConnection::piSetBusSettings(int pBusIdx, CANBus pBus)
{
    setBusConfig(pBusIdx, pBus);
    if (!mHandle) return;
    if (pBus.isActive()) {
        startChannel(pBusIdx, pBus);
    } else {
        stopChannel(pBusIdx);
    }
}

bool GsUsbConnection::piGetBusSettings(int pBusIdx, CANBus &pBus)
{
    return getBusConfig(pBusIdx, pBus);
}

void GsUsbConnection::piSuspend(bool pSuspend)
{
    setCapSuspended(pSuspend);
    if (isCapSuspended()) getQueue().flush();
}

void GsUsbConnection::pollUsb()
{
    if (!mHandle) return;

    unsigned char buf[FRAME_SIZE * 16];
    //Read a few batches per tick; the 1 ms timeout means an idle bus costs one short wait.
    for (int batch = 0; batch < 64; ++batch) {
        int transferred = 0;
        int rc = libusb_bulk_transfer(mHandle, EP_BULK_IN, buf, sizeof(buf), &transferred, 1);
        if (rc == LIBUSB_ERROR_TIMEOUT) break;
        if (rc != 0) {
            shutdownAfterError(QString("gs_usb: USB read failed (%1)").arg(libusb_error_name(rc)));
            return;
        }
        for (int off = 0; off + FRAME_SIZE <= transferred; off += FRAME_SIZE) {
            handleHostFrame(buf + off);
        }
        if (transferred < static_cast<int>(sizeof(buf))) break;
    }
}

void GsUsbConnection::handleHostFrame(const unsigned char *p)
{
    //Our own transmit echoes come back with an echo_id other than 0xFFFFFFFF; they are not received frames.
    if (qFromLittleEndian<quint32>(p) != ECHO_RX) return;

    const quint32 canId = qFromLittleEndian<quint32>(p + 4);
    if (canId & CAN_ERR_FLAG) return; //error frames are not shown as traffic

    const int dlc = qMin<int>(p[8], 8);
    const quint8 channel = p[9];
    const bool extended = canId & CAN_EFF_FLAG;

    CommFrame frame;
    frame.setTimeStamp(CommFrame::TimeStamp(0, QDateTime::currentMSecsSinceEpoch() * 1000ll));
    frame.setFrameId(canId & (extended ? 0x1FFFFFFFu : 0x7FFu));
    frame.setExtendedFrameFormat(extended);
    frame.setFrameType((canId & CAN_RTR_FLAG) ? CommFrame::RemoteRequestFrame : CommFrame::CANDataFrame);
    frame.setBus(channel);
    frame.setPayload(QByteArray(reinterpret_cast<const char *>(p + 12), dlc));

    if (isCapSuspended()) return;
    CommFrame *slot = getQueue().get();
    if (slot) {
        *slot = frame;
        checkTargettedFrame(frame);
        getQueue().queue();
    }
}

bool GsUsbConnection::piSendFrame(const CommFrame &frame)
{
    if (!mHandle) return false;
    if (frame.isFlexRay()) return false;
    if (frame.frameType() == CommFrame::ErrorFrame) return true;   //never send error frames to an adapter
    if (frame.frameType() == CommFrame::CANFDDataFrame) {
        emit debugOutput("gs_usb: CAN FD is not supported by this connection yet");
        return false;
    }

    const QByteArray payload = frame.payload();
    if (payload.size() > 8) return false;

    const bool extended = frame.hasExtendedFrameFormat();
    quint32 canId = frame.frameId() & (extended ? 0x1FFFFFFFu : 0x7FFu);
    if (extended) canId |= CAN_EFF_FLAG;
    if (frame.frameType() == CommFrame::RemoteRequestFrame) canId |= CAN_RTR_FLAG;

    unsigned char out[FRAME_SIZE];
    std::memset(out, 0, sizeof(out));
    qToLittleEndian<quint32>(0u, out);            //echo_id 0 for host transmits
    qToLittleEndian<quint32>(canId, out + 4);
    out[8] = static_cast<unsigned char>(payload.size());
    out[9] = frame.getBus();
    std::memcpy(out + 12, payload.constData(), payload.size());

    int transferred = 0;
    int rc = libusb_bulk_transfer(mHandle, EP_BULK_OUT, out, FRAME_SIZE, &transferred, 100);
    if (rc != 0 || transferred != FRAME_SIZE) {
        emit debugOutput(QString("gs_usb: transmit failed (%1)").arg(libusb_error_name(rc)));
        return false;
    }
    return true;
}

#else // !HAVE_LIBUSB

QStringList GsUsbConnection::availableDevices()
{
    return QStringList();
}

bool GsUsbConnection::openDevice() { return false; }
void GsUsbConnection::closeDevice() {}
bool GsUsbConnection::readBtConst(int, BtConst &) { return false; }
bool GsUsbConnection::startChannel(int, const CANBus &) { return false; }
bool GsUsbConnection::stopChannel(int) { return false; }
void GsUsbConnection::shutdownAfterError(const QString &reason) { emit error(reason); }
void GsUsbConnection::pollUsb() {}
void GsUsbConnection::handleHostFrame(const unsigned char *) {}

void GsUsbConnection::piStarted()
{
    emit error("gs_usb: this build of SavvyCAN has no libusb, so the USB2CAN adapter is unavailable");
}
void GsUsbConnection::piStop() {}
void GsUsbConnection::piSetBusSettings(int pBusIdx, CANBus pBus) { setBusConfig(pBusIdx, pBus); }
bool GsUsbConnection::piGetBusSettings(int pBusIdx, CANBus &pBus) { return getBusConfig(pBusIdx, pBus); }
void GsUsbConnection::piSuspend(bool pSuspend) { setCapSuspended(pSuspend); }
bool GsUsbConnection::piSendFrame(const CommFrame &) { return false; }

#endif // HAVE_LIBUSB

bool GsUsbConnection::computeBitTiming(quint32 bitrate, const BtConst &limits, BitTiming &out)
{
    if (bitrate == 0 || limits.fclk == 0) return false;
    const quint32 brpInc = limits.brpInc ? limits.brpInc : 1;
    bool found = false;
    double bestError = 1.0;

    for (quint64 brp = limits.brpMin; brp <= limits.brpMax; brp += brpInc) {
        if (brp == 0) continue;
        const quint64 perBit = static_cast<quint64>(brp) * bitrate;
        if (limits.fclk % perBit != 0) continue;           //this prescaler can't give exactly this bitrate
        const quint64 total = limits.fclk / perBit;         //time quanta per bit: 1 + tseg1 + tseg2
        for (quint32 tseg2 = limits.tseg2Min; tseg2 <= limits.tseg2Max; ++tseg2) {
            if (total < 1u + tseg2) continue;
            const quint64 tseg1 = total - 1u - tseg2;
            if (tseg1 < limits.tseg1Min || tseg1 > limits.tseg1Max) continue;
            const double samplePoint = double(1u + tseg1) / double(total);
            const double error = qAbs(samplePoint - 0.875);
            if (!found || error < bestError) {
                found = true;
                bestError = error;
                const quint32 tseg1Q = static_cast<quint32>(tseg1);
                out.propSeg    = tseg1Q / 2;
                out.phaseSeg1  = tseg1Q - out.propSeg;
                out.phaseSeg2  = tseg2;
                out.sjw        = qMin<quint32>(limits.sjwMax, tseg2);
                out.brp        = static_cast<quint32>(brp);
            }
        }
    }
    return found;
}
