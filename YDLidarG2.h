// YDLidarG2.h
// ydlidar g2 driver for arduino uno r4
//
// wiring:
//   g2 tx  -> pin 0 (serial1 rx)
//   g2 rx  -> pin 1 (serial1 tx)
//   g2 gnd -> gnd
//   g2 vcc -> 5v motor (external) + 3.3v logic
//   g2 dtr -> motorPin (motor enable)

#pragma once
#include <Arduino.h>

// ---------- protocol constants ----------
#define LIDAR_BAUD      230400
#define CMD_SYNC        0xA5
#define CMD_STOP        0x65
#define CMD_SCAN        0x60
#define CMD_GET_INFO    0x90
#define CMD_GET_HEALTH  0x91
#define ANS_SYNC1       0xA5
#define ANS_SYNC2       0x5A
#define ANS_TYPE_HEALTH 0x06
#define ANS_TYPE_INFO   0x04
#define ANS_TYPE_SCAN   0x81
#define PKT_HEADER      0x55AA
#define RESULT_OK       0
#define RESULT_TIMEOUT  1
#define RESULT_FAIL     2
#define MAX_SAMPLES     128

// ---------- structs ----------
struct G2DeviceInfo {
    uint8_t  model;
    uint16_t firmware;
    uint8_t  hardware;
    uint8_t  serialnum[16];
};

struct __attribute__((packed)) G2Health {
    uint8_t  status;     // 0 = good
    uint16_t error_code;
};

struct G2ScanPoint {
    float    angle;      // degrees [0, 360)
    uint16_t distance;   // mm, 0 = invalid
    uint16_t intensity;
};

struct __attribute__((packed)) AnsHeader {
    uint8_t  sync1;
    uint8_t  sync2;
    uint32_t size_sub : 30;
    uint32_t subType  :  2;
    uint8_t  type;
};

// ---------- main class ----------
class YDLidarG2 {
public:
    explicit YDLidarG2(HardwareSerial& serial, int8_t motorPin = -1);

    bool    begin(uint32_t timeout_ms = 2000);
    bool    startScan(uint32_t timeout_ms = 2000);
    void    stop();
    bool    update();  // call every loop(); returns true on full scan

    // accessors — valid after update() returns true
    uint16_t getDistance(uint16_t deg) const;
    uint16_t getIntensity(uint16_t deg) const;
    uint16_t getValidBinCount() const;
    const G2ScanPoint* getScanPoints(uint16_t& count) const;

    // call before startScan()
    uint8_t getHealth(G2Health& health, uint32_t timeout_ms = 500);
    uint8_t getDeviceInfo(G2DeviceInfo& info, uint32_t timeout_ms = 500);

private:
    HardwareSerial& _serial;
    int8_t          _motorPin;
    bool            _scanning;

    G2ScanPoint _points[360];     // published scan
    G2ScanPoint _workPoints[360]; // accumulation buffer
    uint16_t    _count;
    uint16_t    _validBinsWork;
    uint16_t    _validBinsLast;
    bool        _scanReady;

    float _lastPacketStartAngle;
    bool  _haveLastPacketAngle;

    // parser state machine
    enum ParseState : uint8_t {
        WAIT_H1, WAIT_H2,
        READ_CT, READ_LSN,
        READ_FSA_L, READ_FSA_H,
        READ_LSA_L, READ_LSA_H,
        READ_CS_L,  READ_CS_H,
        READ_DATA
    };

    ParseState _state;
    uint8_t    _ct;
    uint8_t    _lsn;
    uint16_t   _fsa;
    uint16_t   _lsa;
    uint16_t   _cs;
    uint16_t   _csCalc;
    uint8_t    _dataBuf[MAX_SAMPLES * 3];
    uint16_t   _dataBufIdx;
    bool       _newScanStarted;

    void    sendCommand(uint8_t cmd);
    uint8_t waitResponseHeader(AnsHeader& hdr, uint32_t timeout_ms);
    bool    processPacket();
    float   angleCorrect(uint16_t dist_mm) const;
    void    motorEnable(bool on);
};
