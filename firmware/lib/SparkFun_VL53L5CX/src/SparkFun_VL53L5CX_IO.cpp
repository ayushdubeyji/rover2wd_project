/*
  This is a library written for the ST VL53L5CX Time-of-flight sensor
  SparkFun sells these at its website:
  https://www.sparkfun.com/products/18642

  Do you like this library? Help support open source hardware. Buy a board!

  Written by Ricardo Ramos  @ SparkFun Electronics, October 22nd, 2021
  This file implements the VL53L5CX I2C driver class.

  This library uses ST's VL53L5CX driver and parts of Simon Levy's VL53L5CX
  Arduino library available at https://github.com/simondlevy/VL53L5/tree/main/src/st

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.
  You should have received a copy of the GNU General Public License
  along with this program. If not, see <http://www.gnu.org/licenses/>.
*/

#include "SparkFun_VL53L5CX_IO.h"
#include "SparkFun_VL53L5CX_Library_Constants.h"

SemaphoreHandle_t SparkFun_VL53L5CX_IO::s_busMutex = nullptr;

namespace {
struct ScopedI2cLock {
    ScopedI2cLock() {
        if (SparkFun_VL53L5CX_IO::s_busMutex != nullptr) {
            xSemaphoreTake(SparkFun_VL53L5CX_IO::s_busMutex, portMAX_DELAY);
        }
    }
    ~ScopedI2cLock() {
        if (SparkFun_VL53L5CX_IO::s_busMutex != nullptr) {
            xSemaphoreGive(SparkFun_VL53L5CX_IO::s_busMutex);
        }
    }
};
}

bool SparkFun_VL53L5CX_IO::begin(byte address, TwoWire &wirePort)
{
    _address = address;
    _i2cPort = &wirePort;
    return isConnected();
}

bool SparkFun_VL53L5CX_IO::isConnected()
{
    ScopedI2cLock lk;
    _i2cPort->beginTransmission(_address);
    if (_i2cPort->endTransmission() != 0)
        return (false);
    return (true);
}

void SparkFun_VL53L5CX_IO::setAddress(uint8_t newAddress)
{
    _address = newAddress;
}

// Must be able to write 32,768 bytes at a time
uint8_t SparkFun_VL53L5CX_IO::writeMultipleBytes(uint16_t registerAddress, uint8_t *buffer, uint16_t bufferSize)
{
    uint8_t i2cError = 0;
    uint32_t startSpot = 0;
    uint32_t bytesToSend = bufferSize;
    uint32_t chunkCount = 0;
    while (bytesToSend > 0)
    {
        uint32_t len = bytesToSend;
        if (len > (uint32_t)(wireMaxPacketSize - 2))
            len = (uint32_t)(wireMaxPacketSize - 2);

        {
            ScopedI2cLock lk;
            _i2cPort->beginTransmission((uint8_t)_address);
            _i2cPort->write(highByte(registerAddress));
            _i2cPort->write(lowByte(registerAddress));
            _i2cPort->write(&buffer[startSpot], len);
            i2cError = _i2cPort->endTransmission();
        }
        if (i2cError != 0)
            return (i2cError);

        startSpot += len;
        bytesToSend -= len;
        registerAddress += (uint16_t)len;
        if ((++chunkCount & 0x1FU) == 0U)
            vTaskDelay(1);
    }
    return (i2cError);
}

uint8_t SparkFun_VL53L5CX_IO::readMultipleBytes(uint16_t registerAddress, uint8_t *buffer, uint16_t bufferSize)
{
    if (bufferSize == 0)
        return (0);

    ScopedI2cLock lk;
    for (uint8_t attempt = 0; attempt < 2; ++attempt)
    {
        const bool send_stop = (attempt != 0);
        _i2cPort->beginTransmission(_address);
        _i2cPort->write(highByte(registerAddress));
        _i2cPort->write(lowByte(registerAddress));
        uint8_t i2cError = _i2cPort->endTransmission(send_stop);
        if (i2cError != 0)
            continue;

        const size_t got = _i2cPort->requestFrom((uint8_t)_address, (size_t)bufferSize);
        if (got == (size_t)bufferSize)
        {
            for (uint16_t x = 0; x < bufferSize; x++)
                buffer[x] = (uint8_t)_i2cPort->read();
            return (0);
        }
        while (_i2cPort->available())
            (void)_i2cPort->read();
    }
    return (1);
}

uint8_t SparkFun_VL53L5CX_IO::readSingleByte(uint16_t registerAddress)
{
    ScopedI2cLock lk;
    _i2cPort->beginTransmission(_address);
    _i2cPort->write(highByte(registerAddress));
    _i2cPort->write(lowByte(registerAddress));
    _i2cPort->endTransmission();
    _i2cPort->requestFrom(_address, (size_t)1);
    return (uint8_t)_i2cPort->read();
}

uint8_t SparkFun_VL53L5CX_IO::writeSingleByte(uint16_t registerAddress, uint8_t const value)
{
    ScopedI2cLock lk;
    _i2cPort->beginTransmission(_address);
    _i2cPort->write(highByte(registerAddress));
    _i2cPort->write(lowByte(registerAddress));
    _i2cPort->write(value);
    return _i2cPort->endTransmission();
}
