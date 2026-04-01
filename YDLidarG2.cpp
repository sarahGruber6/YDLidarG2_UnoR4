// YDLidarG2.cpp

#include "YDLidarG2.h"
#include <math.h>

// ---------- constructor ----------
YDLidarG2::YDLidarG2(HardwareSerial& serial, int8_t motorPin)
    : _serial(serial)
    , _motorPin(motorPin)
    , _scanning(false)
    , _count(0)
    , _validBinsWork(0)
    , _validBinsLast(0)
    , _scanReady(false)
    , _lastPacketStartAngle(0.0f)
    , _haveLastPacketAngle(false)
    , _state(WAIT_H1)
    , _ct(0), _lsn(0), _fsa(0), _lsa(0), _cs(0), _csCalc(0)
    , _dataBufIdx(0)
    , _newScanStarted(false)
{
    memset(_points,     0, sizeof(_points));
    memset(_workPoints, 0, sizeof(_workPoints));
    memset(_dataBuf,    0, sizeof(_dataBuf));
}

// ---------- public api ----------
bool YDLidarG2::begin(uint32_t timeout_ms) {
    if(_motorPin >= 0){
        pinMode(_motorPin, OUTPUT);
        motorEnable(false); // motor off till start
    }

    _serial.begin(LIDAR_BAUD);

    // flush power-on noise
    uint32_t t = millis();
    while(millis() - t < 200){
        if(_serial.available()) _serial.read();
    }

    return true;
}

bool YDLidarG2::startScan(uint32_t timeout_ms) {
    if(_scanning) stop();

    motorEnable(true);
    delay(200); // spin up

    sendCommand(CMD_SCAN);

    AnsHeader hdr;
    if(waitResponseHeader(hdr, timeout_ms) != RESULT_OK) return false;
    if(hdr.type != ANS_TYPE_SCAN)                        return false;

    // reset parser
    _state               = WAIT_H1;
    _dataBufIdx          = 0;
    _newScanStarted      = false;
    _count               = 0;
    _scanReady           = false;
    _validBinsWork       = 0;
    _validBinsLast       = 0;
    _lastPacketStartAngle = 0.0f;
    _haveLastPacketAngle  = false;

    memset(_points,     0, sizeof(_points));
    memset(_workPoints, 0, sizeof(_workPoints));

    _scanning = true;
    return true;
}

void YDLidarG2::stop() {
    sendCommand(CMD_STOP);
    delay(10);
    motorEnable(false);
    _scanning = false;
    delay(50);
    while(_serial.available()) _serial.read(); // flush
}

bool YDLidarG2::update() {
    _scanReady = false;

    while(_serial.available()){
        uint8_t b = (uint8_t)_serial.read();

        switch(_state){
        case WAIT_H1:
            if(b == 0xAA){
                _state = WAIT_H2;
            }
            break;

        case WAIT_H2:
            if(b == 0x55){
                _state  = READ_CT;
                _csCalc = PKT_HEADER;
            } else if(b == 0xAA){
                _state = WAIT_H2; // stay half-synced
            } else {
                _state = WAIT_H1;
            }
            break;

        case READ_CT:
            _ct    = b;
            _state = READ_LSN;
            break;

        case READ_LSN:
            _lsn = b;
            if(_lsn == 0 || _lsn > MAX_SAMPLES){
                _state = WAIT_H1;
            } else {
                _state = READ_FSA_L;
            }
            break;

        case READ_FSA_L:
            _fsa   = b;
            _state = READ_FSA_H;
            break;

        case READ_FSA_H:
            _fsa  |= ((uint16_t)b << 8);
            _state = READ_LSA_L;
            break;

        case READ_LSA_L:
            _lsa   = b;
            _state = READ_LSA_H;
            break;

        case READ_LSA_H:
            _lsa  |= ((uint16_t)b << 8);
            _state = READ_CS_L;
            break;

        case READ_CS_L:
            _cs    = b;
            _state = READ_CS_H;
            break;

        case READ_CS_H:
            _cs        |= ((uint16_t)b << 8);
            _dataBufIdx = 0;
            _state      = READ_DATA;
            break;

        case READ_DATA:
            if(_dataBufIdx < (uint16_t)_lsn * 3){
                _dataBuf[_dataBufIdx++] = b;
            } else {
                _state      = WAIT_H1; // overrun — resync
                _dataBufIdx = 0;
                break;
            }

            if(_dataBufIdx == (uint16_t)_lsn * 3){
                bool done   = processPacket();
                _state      = WAIT_H1;
                _dataBufIdx = 0;

                if(done){
                    _scanReady = true;
                    return true;
                }
            }
            break;
        }
    }

    return false;
}

// ---------- accessors ----------
uint16_t YDLidarG2::getDistance(uint16_t deg) const {
    if(deg >= 360) return 0;
    return _points[deg].distance;
}

uint16_t YDLidarG2::getIntensity(uint16_t deg) const {
    if(deg >= 360) return 0;
    return _points[deg].intensity;
}

uint16_t YDLidarG2::getValidBinCount() const {
    return _validBinsLast;
}

const G2ScanPoint* YDLidarG2::getScanPoints(uint16_t& count) const {
    count = _count;
    return _points;
}

// ---------- device info ----------
uint8_t YDLidarG2::getHealth(G2Health& health, uint32_t timeout_ms) {
    sendCommand(CMD_GET_HEALTH);

    AnsHeader hdr;
    uint8_t r = waitResponseHeader(hdr, timeout_ms);
    if(r != RESULT_OK)               return r;
    if(hdr.type != ANS_TYPE_HEALTH)  return RESULT_FAIL;

    uint8_t* buf = (uint8_t*)&health;
    uint32_t t   = millis();
    uint8_t  pos = 0;

    while(millis() - t < timeout_ms && pos < sizeof(G2Health)){
        if(_serial.available()) buf[pos++] = (uint8_t)_serial.read();
    }
    return (pos == sizeof(G2Health)) ? RESULT_OK : RESULT_TIMEOUT;
}

uint8_t YDLidarG2::getDeviceInfo(G2DeviceInfo& info, uint32_t timeout_ms) {
    sendCommand(CMD_GET_INFO);

    AnsHeader hdr;
    uint8_t r = waitResponseHeader(hdr, timeout_ms);
    if(r != RESULT_OK)              return r;
    if(hdr.type != ANS_TYPE_INFO)   return RESULT_FAIL;

    uint8_t* buf = (uint8_t*)&info;
    uint32_t t   = millis();
    uint8_t  pos = 0;

    while(millis() - t < timeout_ms && pos < sizeof(G2DeviceInfo)){
        if(_serial.available()) buf[pos++] = (uint8_t)_serial.read();
    }
    return (pos == sizeof(G2DeviceInfo)) ? RESULT_OK : RESULT_TIMEOUT;
}

// ---------- private helpers ----------
void YDLidarG2::sendCommand(uint8_t cmd) {
    uint8_t pkt[2] = { CMD_SYNC, cmd };
    _serial.write(pkt, 2);
}

uint8_t YDLidarG2::waitResponseHeader(AnsHeader& hdr, uint32_t timeout_ms) {
    uint8_t* buf = (uint8_t*)&hdr;
    uint8_t  pos = 0;
    uint32_t t   = millis();

    while(millis() - t < timeout_ms){
        if(!_serial.available()) continue;
        uint8_t b = (uint8_t)_serial.read();

        if(pos == 0 && b != ANS_SYNC1){ continue; }
        if(pos == 1 && b != ANS_SYNC2){ pos = 0; continue; }

        buf[pos++] = b;
        if(pos == sizeof(AnsHeader)) return RESULT_OK;
    }
    return RESULT_TIMEOUT;
}

// decode buffered packet into _workPoints[]; returns true on revolution wrap
// sample encoding (3 bytes):
//   intensity = s0 + (s1 & 0x03) << 8
//   distance  = (s2 << 6) | (s1 >> 2)  [mm]
bool YDLidarG2::processPacket() {
    float angleFSA = (_fsa >> 1) / 64.0f;
    float angleLSA = (_lsa >> 1) / 64.0f;

    // normalise
    while(angleFSA <   0.0f) angleFSA += 360.0f;
    while(angleFSA >= 360.0f) angleFSA -= 360.0f;
    while(angleLSA <   0.0f) angleLSA += 360.0f;
    while(angleLSA >= 360.0f) angleLSA -= 360.0f;

    // detect revolution wrap (prev start was high, current is low)
    bool wrapped = false;
    if(_haveLastPacketAngle){
        if(_lastPacketStartAngle - angleFSA > 180.0f){
            wrapped = true;
        }
    }
    _lastPacketStartAngle = angleFSA;
    _haveLastPacketAngle  = true;

    // on wrap, publish work buffer then reset it
    if(wrapped){
        memcpy(_points, _workPoints, sizeof(_points));
        _validBinsLast = _validBinsWork;
        _count = 0;
        for(uint16_t i = 0; i < 360; i++){
            if(_points[i].distance > 0) _count++;
        }

        memset(_workPoints, 0, sizeof(_workPoints));
        _validBinsWork = 0;

        if(_validBinsLast < 200) return false;
    }

    float diffAngle = angleLSA - angleFSA;
    if(diffAngle < 0.0f) diffAngle += 360.0f;

    for(uint8_t i = 0; i < _lsn; i++){
        uint8_t s0 = _dataBuf[i * 3 + 0];
        uint8_t s1 = _dataBuf[i * 3 + 1];
        uint8_t s2 = _dataBuf[i * 3 + 2];

        uint16_t intensity = (uint16_t)s0 + ((uint16_t)(s1 & 0x03) << 8);
        uint16_t dist_mm   = ((uint16_t)s2 << 6) | (s1 >> 2);

        if(dist_mm == 0)                         continue;
        if(dist_mm < 100 || dist_mm > 8000)      continue;

        float angle = (_lsn > 1)
            ? angleFSA + ((float)i * diffAngle / (float)(_lsn - 1))
            : angleFSA;

        angle += angleCorrect(dist_mm);

        while(angle <   0.0f) angle += 360.0f;
        while(angle >= 360.0f) angle -= 360.0f;

        uint16_t deg = (uint16_t)angle;
        if(deg >= 360) deg = 0;

        bool wasEmpty = (_workPoints[deg].distance == 0);

        if(wasEmpty || dist_mm < _workPoints[deg].distance ||
           intensity > _workPoints[deg].intensity){

            _workPoints[deg].angle     = angle;
            _workPoints[deg].distance  = dist_mm;
            _workPoints[deg].intensity = intensity;

            if(wasEmpty) _validBinsWork++;
        }
    }

    return wrapped && (_validBinsLast >= 40);
}

// optical angle correction — from ydlidar sdk (ydlidar_driver.cpp ~L1007)
float YDLidarG2::angleCorrect(uint16_t dist_mm) const {
    if(dist_mm == 0) return 0.0f;
    float d = (float)dist_mm;
    return atan(21.8f * (155.3f - d) / (155.3f * d)) * (180.0f / (float)M_PI);
}

void YDLidarG2::motorEnable(bool on) {
    if(_motorPin < 0) return;
    digitalWrite(_motorPin, on ? HIGH : LOW);
}
