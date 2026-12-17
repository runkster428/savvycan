#ifndef GSUSB_CONNECTION_H
#define GSUSB_CONNECTION_H

#include <QStringList>
#include <QByteArray>
#include <QtGlobal>
#include "canconnection.h"

class QTimer;
struct libusb_context;
struct libusb_device_handle;

/*
 * CAN over a gs_usb (candleLight protocol) USB adapter: the Innomaker USB2CAN and USB2CAN X2
 * (USB VID 0x1d50, PID 0x606f). The adapter's protocol is open, so SavvyCAN talks to it directly over
 * libusb; no vendor Qt plugin is needed.
 *
 * Classic CAN only (no CAN FD). Each channel of the device is one bus (bus 0 and bus 1 on the X2).
 * A channel is only started when its bus settings have been configured and it is active.
 *
 * On Windows the adapter needs the WinUSB driver (install it once with Zadig if it isn't bound already).
 * Built only when SavvyCAN is built with libusb (HAVE_LIBUSB); otherwise the connection reports that it
 * isn't available.
 *
 * The port is the device's USB serial number, or empty for the first adapter found.
 */
class GsUsbConnection : public CANConnection
{
    Q_OBJECT

public:
    static constexpr quint16 USB_VID = 0x1d50;
    static constexpr quint16 USB_PID = 0x606f;

    GsUsbConnection(QString serialNumber, int busSpeed = 500000, bool listenOnly = false);
    ~GsUsbConnection() override;

    static bool isAvailable();                 //built with libusb
    static QStringList availableDevices();     //serial numbers of the connected adapters

    //Pure helper, unit-testable without hardware: the gs_usb bit timing that gives bitrate with a sample point
    //closest to 87.5%, from the limits the device reports in BT_CONST. Returns false if no timing fits.
    struct BitTiming { quint32 propSeg; quint32 phaseSeg1; quint32 phaseSeg2; quint32 sjw; quint32 brp; };
    struct BtConst   { quint32 feature; quint32 fclk; quint32 tseg1Min; quint32 tseg1Max; quint32 tseg2Min;
                       quint32 tseg2Max; quint32 sjwMax; quint32 brpMin; quint32 brpMax; quint32 brpInc; };
    static bool computeBitTiming(quint32 bitrate, const BtConst &limits, BitTiming &out);

protected:
    void piStarted() override;
    void piStop() override;
    void piSetBusSettings(int pBusIdx, CANBus pBus) override;
    bool piGetBusSettings(int pBusIdx, CANBus &pBus) override;
    void piSuspend(bool pSuspend) override;
    bool piSendFrame(const CommFrame &frame) override;

private:
    bool openDevice();
    void closeDevice();
    bool readBtConst(int channel, BtConst &out);
    bool startChannel(int channel, const CANBus &bus);
    bool stopChannel(int channel);
    void shutdownAfterError(const QString &reason);
    void pollUsb();
    void handleHostFrame(const unsigned char *frame);

    QString mSerial;
    int mBusSpeed;      //bitrate for channel 0 when no bus settings have been made
    int mNumChannels;
#ifdef HAVE_LIBUSB
    libusb_context *mContext;
    libusb_device_handle *mHandle;
    QTimer *mPollTimer;
#endif
};

#endif // GSUSB_CONNECTION_H
