/*******************************************************************************
  Copyright(c) 2026 Jasem Mutlaq. All rights reserved.

  Pegasus Ultimate Power Box V3 Driver.

  This program is free software; you can redistribute it and/or modify it
  under the terms of the GNU General Public License as published by the Free
  Software Foundation; either version 2 of the License, or (at your option)
  any later version.

  This program is distributed in the hope that it will be useful, but WITHOUT
  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
  FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
  more details.

  You should have received a copy of the GNU Library General Public License
  along with this library; see the file COPYING.LIB.  If not, write to
  the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
  Boston, MA 02110-1301, USA.

  The full GNU General Public License is included in this distribution in the
  file called LICENSE.
*******************************************************************************/

#include "pegasus_ppbadv3.h"
#include "indicom.h"
#include "connectionplugins/connectionserial.h"

#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iterator>
#include <limits>
#include <memory>
#include <string>
#include <termios.h>
#include <sys/ioctl.h>

namespace PegasusAstro
{

namespace
{

//==============================================================================================
// Global driver singleton
//==============================================================================================
std::unique_ptr<PegasusAstro::PPBADV3> ppbadv3(new PegasusAstro::PPBADV3());

} // anonymous namespace


//==============================================================================================
// Query Structs
//==============================================================================================

//----------------------------------------------------------------------------------------------
struct PPBADV3::PowerStatus
{
    std::array<bool, POWER_PORT_COUNT> portOn = {false};
    std::array<bool, ADJUSTER_COUNT> adjustableOn = {false};
    std::array<unsigned, DEW_HEATER_COUNT> dewLevel = {0};

    constexpr const char *opcode() { return "PA"; }

    void parse(Parser &in)
    {
        // Response: PA:<port1Pct>:<port2Pct>:<port3Pct>:<port4Pct>:<dew1Pct>:<dew2Pct>:<boostOnOff>
        for (bool &state : portOn)
            state = in.nextInteger() != 0;
        in >> dewLevel >> adjustableOn;
    }
};

//----------------------------------------------------------------------------------------------
struct PPBADV3::AdjusterStatus
{
    std::array<unsigned, ADJUSTER_COUNT> voltage = {0};
    std::array<bool, ADJUSTER_COUNT> on = {false};

    constexpr const char *opcode() { return "AJ"; }

    void parse(Parser &in)
    {
        // Response: AJ:<boostVolts>:<boostOnOff>
        for (unsigned channel = 0; channel < ADJUSTER_COUNT; ++channel)
            in >> voltage.at(channel) >> on.at(channel);
    }
};


//==============================================================================================
// MessageCode
//==============================================================================================

Opcode::Opcode(const char *code)
    : m_code(code)
{}

Opcode::Opcode(std::string code)
    : m_code(std::move(code))
{}

Opcode::Opcode(const char *prefix, unsigned channel)
    : Opcode(std::string(prefix), channel)
{}

Opcode::Opcode(std::string prefix, unsigned channel)
{
    using Limits = std::numeric_limits<std::uint8_t>;
    if (channel + 1 > Limits::max())
        throw std::out_of_range("MessageCode channel out of range");

    auto prefixSize = prefix.size();
    auto port = static_cast<std::uint8_t>(channel + 1u);

    m_code = std::move(prefix);
    m_code.resize(prefixSize + Limits::digits10 + 1);

    char *first = m_code.data() + prefixSize;
    char *last = m_code.data() + m_code.size();
    char *ptr = std::to_chars(first, last, port).ptr;
    auto digitCount = std::distance(first, ptr);
    m_code.resize(prefixSize + digitCount);
}

std::string &&Opcode::code()&& {return std::move(m_code);}


//==============================================================================================
// Message
//==============================================================================================

Message::Message() = default;

template <typename... Args>
Message::Message(Opcode opcode, Args &&...args)
    : m_opcode(std::move(opcode).code())
{
    if (m_opcode.size() <= capacity())
    {
        m_opcode.copy(m_buffer.data(), capacity());
        m_size += m_opcode.size();

        if constexpr (sizeof...(Args) != 0)
        {
            (*this << ... << args);
        }
    }
}

const std::string &Message::opcode() const
{
    return m_opcode;
}

void Message::setOpcode(std::string code)
{
    m_opcode = std::move(code);
}

bool Message::ok() const
{
    return m_size >= 0;
}

int Message::status() const
{
    return m_size < 0 ? m_size : 0;
}

unsigned Message::size() const
{
    return m_size > 0 ? m_size : 0;
}

const char *Message::c_str() const
{
    return m_buffer.data();
}

std::string_view Message::view() const
{
    return std::string_view(m_buffer.data(), m_size);
}

char *Message::data()
{
    return m_buffer.data();
}

void Message::setSize(int n)
{
    m_size = n;
    m_buffer[m_size] = '\0';
}

void Message::clear()
{
    setSize(0);
}

void Message::fail(int ttyErrorCode)
{
    m_size = ttyErrorCode;
}

Message &Message::operator<<(bool flag)
{
    return *this << (flag ? '1' : 0);
}

Message &Message::operator<<(char c)
{
    if (size() + sizeof(kDelimiter) + sizeof(c) <= capacity())
    {
        m_buffer[m_size++] = kDelimiter;
        m_buffer[m_size++] = c;
    }
    return *this;
}

template <typename T, std::enable_if_t<std::is_integral_v<T>, bool>>
Message &Message::operator<<(T number)
{
    unsigned oldSize = m_size;

    if (size() + 2 > capacity())
        return *this;

    char *pos = m_buffer.data() + m_size;
    char *end = m_buffer.data() + capacity();
    *pos++ = kDelimiter;

    auto [ptr, ec] = std::to_chars(pos, end, number);
    if (ec != std::errc{})
    {
        m_buffer[oldSize] = '\0';
        m_size = oldSize;
        return *this;
    }

    m_size += std::distance(pos, ptr);

    return *this;
}

Message &Message::operator<<(Decimal number)
{
    if (size() + 2 > capacity())
        return *this;

    char *pos = m_buffer.data() + size();
    *pos++ = kDelimiter;

    int remaining = capacity() - size();
    int result = std::snprintf(pos, remaining, "%.*f", number.precision(), number.value());

    if (result < 0 || result >= remaining)
        m_buffer.at(m_size) = '\0';
    else
        m_size += sizeof(kDelimiter) + result;

    return *this;
}

Message &Message::operator<<(std::string_view sv)
{
    if (size() + sizeof(kDelimiter) + sv.size() <= capacity())
    {
        m_buffer[m_size++] = kDelimiter;
        sv.copy(m_buffer.data() + m_size, sv.size());
        m_size += sv.size();
    }
    return *this;
}

bool Message::operator==(const char *str) const
{
    return strncmp(c_str(), str, m_size) == 0;
}

bool Message::operator!=(const char *str) const
{
    return strncmp(c_str(), str, m_size) != 0;
}

bool Message::operator==(const Message &rhs) const
{
    return strncmp(c_str(), rhs.c_str(), m_size) == 0;
}

bool Message::operator!=(const Message &rhs) const
{
    return strncmp(c_str(), rhs.c_str(), m_size) != 0;
}


//==============================================================================================
// Parser
//==============================================================================================

Parser::Parser(const Message &response)
    : m_text(response.c_str(), response.size()),
      m_response(&response)
{
    if (nextText() != response.opcode())
        fail("mismatched command code");
}

bool Parser::nextFlag()
{
    std::string_view token(nextText());
    if (token == "1")
        return true;
    if (token != "0")
        fail("invalid boolean field");
    return false;
}

std::int32_t Parser::nextInteger()
{
    std::string_view token(nextText());
    std::int32_t n = 0;
    const char *end = token.data() + token.size();
    auto [ptr, ec] = std::from_chars(token.data(), end, n);
    if ((ec != std::errc()) || (ptr != end))
    {
        fail("invalid integer number field");
        return 0;
    }
    return n;
}

float Parser::nextFloat()
{
    std::string_view token(nextText());
    float x = 0;
    const char *end = token.data() + token.size();
    auto [ptr, ec] = std::from_chars(token.data(), end, x);
    if ((ec != std::errc()) || (ptr != end))
    {
        fail("invalid floating point number field");
        return 0;
    }
    return x;
}

std::string_view Parser::nextText()
{
    if (m_done)
    {
        fail("insufficient fields");
        return {};
    }

    auto pos = m_text.find(kDelimiter);
    std::string_view token = m_text.substr(0, pos);
    if (pos == std::string_view::npos)
        m_done = true;
    else
        m_text.remove_prefix(pos + 1);
    return token;
}

void Parser::skip()
{
    nextText();
}

void Parser::fail(std::string error)
{
    if (ok())
        m_error = std::move(error);
}

bool Parser::ok() const
{
    return m_error.empty();
}

const Message &Parser::response() const
{
    return *m_response;
}

const std::string &Parser::error() const
{
    return m_error;
}

Parser &Parser::operator>>(bool &flag)
{
    flag = nextFlag();
    return *this;
}

template <typename T, std::enable_if_t<std::is_integral_v<T>, bool>>
Parser &Parser::operator>>(T &number)
{
    number = nextInteger();
    return *this;
}

template <typename T, std::enable_if_t<std::is_floating_point_v<T>, bool>>
Parser &Parser::operator>>(T &number)
{
    number = nextFloat();
    return *this;
}

Parser &Parser::operator>>(std::string_view &text)
{
    text = nextText();
    return *this;
}

Parser &Parser::operator>>(std::string &text)
{
    text = nextText();
    return *this;
}

Parser &Parser::operator>>(decltype(std::ignore))
{
    skip();
    return *this;
}

template <typename T, std::size_t N>
Parser &Parser::operator>>(std::array<T, N> &array)
{
    for (auto &elem : array)
        *this >> elem;
    return *this;
}

template < typename T, std::enable_if_t < !std::is_arithmetic_v<T>, bool >>
Parser &Parser::operator>>(T &object)
{
    object.parse(*this);
    return *this;
}


//==============================================================================================
// Tty
//==============================================================================================

//----------------------------------------------------------------------------------------------
Tty::Tty(int portFD) : m_fd(portFD) {}

//-----------------------------------------------------------------------------
void Tty::drain()
{
    // Consume any leftover read bytes from previous session.
    char buffer[MAXRBUF];
    int nbytes_read = 0;
    tty_read(m_fd, buffer, MAXRBUF, 0, &nbytes_read);
    tcflush(m_fd, TCIOFLUSH);
}

//----------------------------------------------------------------------------------------------
int Tty::write(const Message &command)
{
    int count = 0;
    tcflush(m_fd, TCIOFLUSH);

    // Intrusively append the line ending directly to the message buffer.
    auto &message = const_cast<Message &>(command);
    char *end = message.data() + message.size();
    char *pos = end;
    *pos++ = '\r';
    *pos++ = '\n';

    int status = tty_write(m_fd, command.c_str(), command.size() + sizeof('\r') + sizeof('\n'), &count);

    // Remove the temporary line ending
    *end++ = '\0';
    *end = '\0';

    return status;
}

//----------------------------------------------------------------------------------------------
int Tty::read(Message &response)
{
    int count = 0;
    int status = tty_nread_section(m_fd, response.data(), response.capacity(), '\n', kTimeout, &count);
    tcflush(m_fd, TCIOFLUSH);
    if (status != TTY_OK)
        response.fail(status);

    // Strip carriage return
    if (count > 0 && response.data()[count - 1] == '\r')
        --count;

    response.setSize(count);
    return status;
}


//==============================================================================================
// Device
//==============================================================================================

//----------------------------------------------------------------------------------------------
Device::Device(const char *deviceName)
    : m_deviceName(deviceName)
{}

//-----------------------------------------------------------------------------
void Device::connect(Tty *tty)
{
    m_tty = tty;
}

//-----------------------------------------------------------------------------
void Device::drain()
{
    if (m_tty)
        m_tty->drain();
}

//----------------------------------------------------------------------------------------------
bool Device::send(const Message &command)
{
    LOGF_DEBUG("CMD <%s>", command.c_str());

    if (!m_tty)
        return fail(TTY_PORT_FAILURE);

    if (int status = m_tty->write(command); status != TTY_OK)
        return fail(status);

    return true;
}

//----------------------------------------------------------------------------------------------
Message Device::request(const Message &command)
{
    LOGF_DEBUG("CMD <%s>", command.c_str());

    Message response;
    int status = TTY_OK;

    if (m_tty)
    {
        response.setOpcode(command.opcode());

        for (int i = 0; i < 2; i++)
        {
            status = m_tty->write(command);
            if (status != TTY_OK)
                continue;

            status = m_tty->read(response);
            if (status != TTY_OK)
                continue;

            LOGF_DEBUG("RES <%s>", response.c_str());
            return response;
        }
    }
    else
    {
        status = TTY_PORT_FAILURE;
    }

    fail(status);
    response.fail(status);
    return response;
}

//-----------------------------------------------------------------------------
template <typename... Args>
bool Device::control(Opcode opcode, Args &&... args)
{
    Message command(std::move(opcode), std::forward<Args>(args)...);
    Message response = request(command);
    if (!response.ok())
        return false;

    if (response != command)
    {
        LOGF_WARN("Invalid device acknowledgement <%s> for command <%s>", response.c_str(), command.c_str());
        return false;
    }

    return true;
}

//-----------------------------------------------------------------------------
template <typename T>
std::optional<bool> Device::query(T &status)
{
    Message response = request(Message(status.opcode()));
    if (!response.ok())
        return false;

    Parser fields(response);
    fields >> status;
    if (!check(fields))
        return false;

    return std::nullopt;
}

//-----------------------------------------------------------------------------
template <typename T>
std::optional<bool> Device::poll(T &status)
{
    Message command(status.opcode());
    Message response = request(command);
    if (!response.ok())
        return false;

    Message &cachedResponse = m_responseCache[command.opcode()];
    if (response == cachedResponse)
        return true;

    Parser fields(response);
    fields >> status;
    if (!check(fields))
        return false;

    cachedResponse = std::move(response);

    return std::nullopt;
}

//----------------------------------------------------------------------------------------------
void Device::forget(const std::string &opcode)
{
    m_responseCache.erase(opcode);
}

//----------------------------------------------------------------------------------------------
const char *Device::getDeviceName()
{
    return m_deviceName;
}

//----------------------------------------------------------------------------------------------
bool Device::fail(int ttyErrorCode)
{
    char errorMessage[MAXRBUF];
    tty_error_msg(ttyErrorCode, errorMessage, MAXRBUF);
    LOGF_ERROR("Serial TTY error: %s", errorMessage);
    return false;
}

//-----------------------------------------------------------------------------
bool Device::check(const Parser &p)
{
    if (!p.ok())
    {
        LOGF_WARN("Invalid <%s> response to <%s> command: %s",
                  p.response().c_str(), p.response().opcode().c_str(), p.error().c_str());
        return false;
    }
    return true;
}

//==============================================================================================
// PPBADV3
//==============================================================================================

//-----------------------------------------------------------------------------
PPBADV3::PPBADV3() : INDI::DefaultDevice(),
    INDI::FocuserInterface(this),
    INDI::WeatherInterface(this),
    INDI::PowerInterface(this)
{
    setVersion(1, 0);
}

//-----------------------------------------------------------------------------
const char * PPBADV3::getDefaultName()
{
    return "Pegasus PPBADV3";
}

//-----------------------------------------------------------------------------
bool PPBADV3::handshake()
{
    m_tty.emplace(m_serialConnection->getPortFD());
    m_device->connect(&m_tty.value());

    Message response = m_device->request({"P#"});

    // Check device identification
    if (response.view().find("PPBADV3") == std::string_view::npos)
    {
        LOG_ERROR("Device not recognized as PPBADV3. Please check connection.");
        return false;
    }

    m_setupComplete = false;
    return true;
}


//////////////////////////////////////////////////////////////////////
/// Control Methods
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
bool PPBADV3::setPowerEnabled(unsigned channel, bool on)
{
    return m_device->control({"P", channel}, on ? 100u : 0u);
}

//-----------------------------------------------------------------------------
bool PPBADV3::setAdjustableVoltage(unsigned channel, unsigned voltage)
{
    if (channel != 0u || voltage <= 1u)
        return false;
    return m_device->control("PJ", voltage);
}

//-----------------------------------------------------------------------------
bool PPBADV3::setAdjustableEnabled(unsigned channel, bool enabled)
{
    if (channel != 0u)
        return false;
    return m_device->control("PJ", enabled);
}

//-----------------------------------------------------------------------------
bool PPBADV3::setGlobalAutoDewAggressiveness(unsigned agg)
{
    return m_device->control("DA", agg);
}

//-----------------------------------------------------------------------------
bool PPBADV3::setAutoDewAggressiveness(double values[], unsigned n)
{
    if (n < DEW_HEATER_COUNT)
        return false;

    bool ok = true;

    for (unsigned channel = 0; channel < DEW_HEATER_COUNT; ++channel)
        ok = m_device->control({"DA", channel}, static_cast<unsigned>(values[channel])) &&ok;

    return ok;
}

//-----------------------------------------------------------------------------
bool PPBADV3::setFocuserMaxSpeed(unsigned maxSpeed)
{
    return m_device->control("SS", maxSpeed);
}

//-----------------------------------------------------------------------------
bool PPBADV3::setFocuserMicrostepping(unsigned value)
{
    return m_device->control("MSTEP", value);
}

//-----------------------------------------------------------------------------
bool PPBADV3::setFocuserCurrentLimit(unsigned value)
{
    return m_device->control("MCUR", value);
}

//-----------------------------------------------------------------------------
bool PPBADV3::setFocuserHoldTorque(bool enabled)
{
    return m_device->control("MHLD", enabled);
}

//-----------------------------------------------------------------------------
bool PPBADV3::setPowerOnBoot(ISState *states, int n)
{
    // PS command takes a decimal digit bit mask: 1<P1><P2><P3><P4><Boost>
    constexpr unsigned flagCount = 1 + POWER_PORT_COUNT + ADJUSTER_COUNT;
    std::array<char, flagCount> mask = {1};
    unsigned pos = 0;
    mask.at(pos++) = '1';

    for (int channel = 0; channel < n; ++channel)
        mask.at(pos++) = states[channel] ? '1' : '0';

    return m_device->control("PS", std::string_view(mask.data(), mask.size()));
}

//-----------------------------------------------------------------------------
bool PPBADV3::getPowerOnBoot()
{
    // TODO
    // Device stores power states, we'll read them during getSensorData
    return true;
}

//-----------------------------------------------------------------------------
bool PPBADV3::doCyclePower()
{
    // Query which ports are currently on.
    PowerStatus power;
    if (auto outcome = m_device->query(power); outcome.has_value())
        return *outcome;

    // Turn off all power ports
    bool ok = true;
    for (unsigned channel = 0; channel < POWER_PORT_COUNT; ++channel)
        ok = setPowerEnabled(channel, false) && ok;

    // Turn off all adjustable voltage ports
    for (unsigned channel = 0; channel < ADJUSTER_COUNT; ++channel)
        ok = setAdjustableEnabled(channel, false) && ok;

    // Delay. Suspending the thread isn't pretty, but it has the advantage of
    // preventing the client from altering the port states while the power
    // cycle is in progress.
    usleep(500000); // 500ms

    // Turn on only the power ports that were previously on.
    unsigned channel = 0;
    for (bool on : power.portOn)
    {
        if (on)
            ok = setPowerEnabled(channel++, true) && ok;
    }

    // Turn on only the adjustable voltage ports that were previously on.
    channel = 0;
    for (bool on : power.adjustableOn)
    {
        if (on)
            ok = setAdjustableEnabled(channel++, true) && ok;
    }

    return ok;
}


//////////////////////////////////////////////////////////////////////
/// Updates
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
bool PPBADV3::updateFirmwareVersion()
{
    // Response: PV:<version>
    struct Firmware
    {
        std::string version;
        constexpr const char* opcode() { return "PV"; }
        void parse(Parser &in) { in >> version; }
    };

    Firmware firmware;
    if (auto outcome = m_device->query(firmware); outcome.has_value())
        return *outcome;

    LOGF_INFO("Detected firmware %s", firmware.version.c_str());
    FirmwareTP[FIRMWARE_VERSION].setText(firmware.version);
    FirmwareTP.apply();
    return true;
}

//-----------------------------------------------------------------------------
bool PPBADV3::updatePowerPortStatus()
{
    PowerStatus power;
    if (auto outcome = m_device->poll(power); outcome.has_value())
        return *outcome;

    updateSwitches(PI::PowerChannelsSP, power.portOn);
    updateSwitches(PI::VariableChannelsSP, power.adjustableOn);
    updateNumbers(PI::DewChannelDutyCycleNP, power.dewLevel);
    return true;
}

//-----------------------------------------------------------------------------
bool PPBADV3::updateAdjusterStatus()
{
    AdjusterStatus adjuster;
    if (auto outcome = m_device->poll(adjuster); outcome.has_value())
        return *outcome;

    updateNumbers(PI::VariableChannelVoltsNP, adjuster.voltage);
    return true;
}

//-----------------------------------------------------------------------------
bool PPBADV3::updatePowerConsumption()
{
    struct PowerConsumption
    {
        std::array<float, CONSUMPTION_READING_COUNT> stats = {0};
        std::string uptime = 0;

        constexpr const char *opcode() { return "PC"; }

        void parse(Parser &in)
        {
            // Response: PC:<avgAmps>:<ampHours>:<wattHours>:<uptimeSeconds>
            in >> stats.at(CONSUMPTION_AVG_AMPS) >> stats.at(CONSUMPTION_AMP_HOURS) >> stats.at(CONSUMPTION_WATT_HOURS)
               >> uptime;
        }
    };

    PowerConsumption consumption;
    if (auto outcome = m_device->poll(consumption); outcome.has_value())
        return *outcome;

    updateNumbers(PowerConsumptionNP, consumption.stats);
    updateText(FirmwareTP, consumption.uptime, FIRMWARE_UPTIME);
    return true;
}

//-----------------------------------------------------------------------------
bool PPBADV3::updateStepperStatus()
{
    struct StepperStatus
    {
        std::uint32_t position = 0;
        bool isRunning = false;
        bool isReversed = false;

        constexpr const char *opcode() { return "SA"; }

        void parse(Parser &in)
        {
            // Response: SA:<position>:<isRunning>:<dir>:<maxSpeed>:<microsteps>:<rmsCurrent_mA>:<ihold>
            in >> position >> isRunning >> isReversed;
        }
    };

    StepperStatus stepper;
    if (auto outcome = m_device->poll(stepper); outcome.has_value())
        return *outcome;

    bool positionChanged = stepper.position != FocusAbsPosNP[0].getValue();
    if (positionChanged)
        FI::FocusAbsPosNP[0].setValue(stepper.position);

    if (FocusAbsPosNP.getState() == IPS_BUSY && !stepper.isRunning)
    {
        FI::FocusAbsPosNP.setState(IPS_OK);
        FI::FocusRelPosNP.setState(IPS_OK);
        FI::FocusAbsPosNP.apply();
        FI::FocusRelPosNP.apply();
    }
    else if (positionChanged)
    {
        FocusAbsPosNP.apply();
    }

    if (stepper.isReversed != FocusReverseSP[INDI_ENABLED].getState())
    {
        FI::FocusReverseSP[INDI_ENABLED].setState(stepper.isReversed ? ISS_ON : ISS_OFF);
        FI::FocusReverseSP[INDI_DISABLED].setState(stepper.isReversed ? ISS_OFF : ISS_ON);
        FI::FocusReverseSP.apply();
    }

    return true;
}

//-----------------------------------------------------------------------------
bool PPBADV3::updateUsbStatus()
{
    // TODO: UPB3 code remarks that "USB data may not always be available".

    struct UsbStatus
    {
        std::array<bool, USB_COUNT> on;

        constexpr const char *opcode() { return "UA"; }

        void parse(Parser &in)
        {
            // Response: UA:<U1>:<U2>:<U3>:<U4>:<U5>:<U6>
            in >> on;
        }
    };

    UsbStatus usb;
    if (auto outcome = m_device->poll(usb); outcome.has_value())
        return *outcome;

    updateSwitches(PI::USBPortSP, usb.on);
    return true;
}

//-----------------------------------------------------------------------------
bool PPBADV3::updatePowerReadings()
{
    struct PowerReadings
    {
        std::array<float, N_POWER_SENSORS> values = {0};

        constexpr const char *opcode() { return "VR"; }

        void parse(Parser &in)
        {
            // Response: VR:<volts>:<amps>:<watts>
            float volts = 0;
            float amps = 0;
            in >> volts >> amps;
            values.at(SENSOR_VOLTAGE) = volts;
            values.at(SENSOR_CURRENT) = amps;

            // The watts reading from the device is in integer format, so it is instead
            // calculated here using the P=VI formula for greater precision.
            values.at(SENSOR_POWER) = volts * amps;
        }
    };

    PowerReadings readings;
    if (auto outcome = m_device->poll(readings); outcome.has_value())
        return *outcome;

    updateNumbers(PI::PowerSensorsNP, readings.values);
    return true;
}

//-----------------------------------------------------------------------------
bool PPBADV3::updateEnvironmentReadings()
{
    // TODO: UPB3 code remarks that "ES data may not always be available"

    struct EnvironmentReadings
    {
        float temperature = 0;
        float humidity = 0;
        float dewpoint = 0;
        bool sensorOk = false;

        constexpr const char *opcode() { return "ES"; }

        void parse(Parser &in)
        {
            // Response: ES:<tempC>:<humidity>:<dewpointC>:<sensorOk>
            in >> temperature >> humidity >> dewpoint >> sensorOk;
        }
    };

    EnvironmentReadings environment;
    if (auto outcome = m_device->poll(environment); outcome.has_value())
        return *outcome;

    if (environment.sensorOk)
    {
        WI::setParameterValue("WEATHER_TEMPERATURE", environment.temperature);
        WI::setParameterValue("WEATHER_HUMIDITY", environment.humidity);
        WI::setParameterValue("WEATHER_DEWPOINT", environment.sensorOk);

        if (WI::syncCriticalParameters())
            WI::critialParametersLP.apply();
    }

    WI::ParametersNP.setState(environment.sensorOk ? IPS_OK : IPS_ALERT);
    WI::ParametersNP.apply();
    return true;
}

//-----------------------------------------------------------------------------
template <typename P>
bool PPBADV3::updateSwitch(P prop, bool state, unsigned index, IPState status)
{
    bool changed = false;
    if (prop[index].getState() != state)
    {
        prop[index].setState(state ? ISS_ON : ISS_OFF);
        changed = true;
    }
    if (changed)
    {
        prop.setState(status);
        prop.apply();
    }
    return changed;
}

//-----------------------------------------------------------------------------
template <typename P, typename Range>
bool PPBADV3::updateSwitches(P &prop, const Range &states, IPState status)
{
    unsigned i = 0;
    bool changed = false;
    for (bool state : states)
    {
        if (prop[i].getState() != state)
        {
            prop[i].setState(state ? ISS_ON : ISS_OFF);
            changed = true;
        }
    }
    if (changed)
    {
        prop.setState(status);
        prop.apply();
    }
    return changed;
}

//-----------------------------------------------------------------------------
template <typename P, typename T>
bool PPBADV3::updateNumber(P &prop, T value, unsigned index, IPState status)
{
    bool changed = false;
    if (prop[index].getValue() != value)
    {
        prop[index].setValue(value);
        changed = true;
    }
    if (changed)
    {
        prop.setState(status);
        prop.apply();
    }
    return changed;
}

//-----------------------------------------------------------------------------
template <typename P, typename Range>
bool PPBADV3::updateNumbers(P &prop, const Range &values, IPState status)
{
    unsigned i = 0;
    bool changed = false;
    for (auto value : values)
    {
        if (prop[i].getValue() != value)
        {
            prop[i].setValue(value);
            changed = true;
        }
    }
    if (changed)
    {
        prop.setState(status);
        prop.apply();
    }
    return changed;
}

//-----------------------------------------------------------------------------
template <typename P, typename T>
bool PPBADV3::updateText(P &prop, T &&text, unsigned index, IPState status)
{
    unsigned i = 0;
    bool changed = false;
    if (prop[index].getText() != text)
    {
        prop[i].setText(std::forward<T>(text));
        changed = true;
    }
    if (changed)
    {
        prop.setState(status);
        prop.apply();
    }
    return changed;
}

//-----------------------------------------------------------------------------
template <typename P, typename Range>
bool PPBADV3::updateTexts(P &prop, const Range &texts, IPState status)
{
    unsigned i = 0;
    bool changed = false;
    for (const auto &text : texts)
    {
        if (prop[i].getText() != text)
        {
            prop[i].setText(text);
            changed = true;
        }
    }
    if (changed)
    {
        prop.setState(status);
        prop.apply();
    }
    return changed;
}

//////////////////////////////////////////////////////////////////////
/// PowerInterface Implementation
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
bool PPBADV3::SetPowerPort(size_t port, bool enabled)
{
    return setPowerEnabled(port, enabled);
}

//-----------------------------------------------------------------------------
bool PPBADV3::SetDewPort(size_t port, bool enabled, double dutyCycle)
{
    int percent = static_cast<int>(dutyCycle);
    return m_device->control({"D", unsigned(port)}, enabled ? percent : 0u);
}

//-----------------------------------------------------------------------------
bool PPBADV3::SetVariablePort(size_t port, bool enabled, double voltage)
{
    // The device does not support fractional voltages.
    double truncatedVoltage = std::trunc(voltage);

    // If a fractional voltage was passed in, force an update of the VariableChannelVoltsNP
    // property so that the user sees that the actual voltage is not fractional.
    if (voltage != truncatedVoltage)
        m_responseCache.erase("AJ");

    unsigned integralVolts = static_cast<unsigned>(truncatedVoltage);

    // The device sometimes drops out when emitting successive PJ voltage commands.
    // Query the existing voltage before changing it.
    std::optional<unsigned> currentVoltage;
    std::optional<bool> currentEnabled;
    AdjusterStatus status;
    if (auto outcome = m_device->query(status); !outcome.has_value())
    {
        currentVoltage = status.voltage.at(port);
        currentEnabled = status.on.at(port);
    }

    bool ok = true;
    if (integralVolts != currentVoltage)
        ok = setAdjustableVoltage(port, integralVolts);

    // Don't proceed with enabling the port if setting the voltage failed.
    if (enabled && !ok)
        return false;

    if (enabled != currentEnabled)
        ok = setAdjustableEnabled(port, enabled) && ok;

    return ok;
}

//-----------------------------------------------------------------------------
bool PPBADV3::SetLEDEnabled(bool enabled)
{
    return m_device->control("PL", enabled);
}

//-----------------------------------------------------------------------------
bool PPBADV3::SetAutoDewEnabled(size_t port, bool enabled)
{
    // Per-port autodew: ADW1:<0|1>, ADW2:<0|1>
    return m_device->control({"ADW", unsigned(port)}, enabled);
}

//-----------------------------------------------------------------------------
bool PPBADV3::CyclePower()
{
    LOG_INFO("Starting port power cycling...");
    bool ok = doCyclePower();

    if (ok)
        LOG_INFO("Port power cycling completed");
    else
        LOG_WARN("Errors occurred during port power cycling. Please try again.");

    return ok;
}

//-----------------------------------------------------------------------------
bool PPBADV3::SetUSBPort(size_t port, bool enabled)
{
    return m_device->control({"U", unsigned(port)}, enabled);
}


//////////////////////////////////////////////////////////////////////
/// FocuserInterface Implementation
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
IPState PPBADV3::MoveAbsFocuser(uint32_t targetTicks)
{
    return m_device->control("SM", targetTicks) ? IPS_BUSY : IPS_ALERT;
}

//-----------------------------------------------------------------------------
IPState PPBADV3::MoveRelFocuser(FocusDirection dir, uint32_t ticks)
{
    // The device does not echo a leading positive sign in its response.
    int32_t signedTicks = (dir == FOCUS_INWARD) ? -int32_t(ticks) : int32_t(ticks);
    return m_device->control("SG", signedTicks) ? IPS_BUSY : IPS_ALERT;
}

//-----------------------------------------------------------------------------
bool PPBADV3::AbortFocuser()
{
    Message response = m_device->request({"SH"});
    return response == "SH:1";
}

//-----------------------------------------------------------------------------
bool PPBADV3::ReverseFocuser(bool enabled)
{
    return m_device->control("SR", enabled);
}

//-----------------------------------------------------------------------------
bool PPBADV3::SyncFocuser(uint32_t ticks)
{
    return m_device->control("SC", ticks);
}

//-----------------------------------------------------------------------------
bool PPBADV3::SetFocuserBacklash(int32_t steps)
{
    // PPBADV3 doesn't have explicit backlash command in documentation
    // TODO: Handle this in software
    INDI_UNUSED(steps);
    LOG_WARN("Focuser backlash is not supported");
    return true;
}

//-----------------------------------------------------------------------------
bool PPBADV3::SetFocuserBacklashEnabled(bool enabled)
{
    // PPBADV3 doesn't have explicit backlash command in documentation
    INDI_UNUSED(enabled);
    LOG_WARN("Focuser backlash is not supported");
    return true;
}


//////////////////////////////////////////////////////////////////////
/// Parameter Handlers
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
bool PPBADV3::ISNewSwitch(const char * dev, const char * name, ISState * states, char * names[], int n)
{
    if (dev && !strcmp(dev, getDeviceName()))
    {
        // Reboot
        if (RebootSP.isNameMatch(name))
        {
            RebootSP.setState(reboot() ? IPS_OK : IPS_ALERT);
            RebootSP.apply();
            LOG_INFO("Rebooting device...");
            return true;
        }

        // Power on boot
        // TODO: Read states upon connection
        if (PowerOnBootSP.isNameMatch(name))
        {
            PowerOnBootSP.update(states, names, n);
            PowerOnBootSP.setState(setPowerOnBoot(states, n) ? IPS_OK : IPS_ALERT);
            PowerOnBootSP.apply();
            saveConfig(PowerOnBootSP);
            return true;
        }

        // Focuser Interface
        if (FI::processSwitch(dev, name, states, names, n))
            return true;

        // Power Interface
        if (PI::processSwitch(dev, name, states, names, n))
            return true;
    }

    return DefaultDevice::ISNewSwitch(dev, name, states, names, n);
}

//-----------------------------------------------------------------------------
bool PPBADV3::ISNewNumber(const char * dev, const char * name, double values[], char * names[], int n)
{
    if (dev && !strcmp(dev, getDeviceName()))
    {
        // Auto Dew Aggressiveness (Global)
        if (AutoDewAggNP.isNameMatch(name))
        {
            if (setGlobalAutoDewAggressiveness(static_cast<uint8_t>(values[0])))
            {
                AutoDewAggNP[0].setValue(values[0]);
                AutoDewAggNP.setState(IPS_OK);
            }
            else
            {
                AutoDewAggNP.setState(IPS_ALERT);
            }
            AutoDewAggNP.apply();
            // TODO: Save config?
            return true;
        }

        // Auto Dew Aggressiveness per Port
        if (AutoDewAggPerPortNP.isNameMatch(name))
        {
            if (setAutoDewAggressiveness(values, n))
            {
                AutoDewAggPerPortNP.update(values, names, n);
                AutoDewAggPerPortNP.setState(IPS_OK);
            }
            else
            {
                AutoDewAggPerPortNP.setState(IPS_ALERT);
            }
            AutoDewAggPerPortNP.apply();
            saveConfig(AutoDewAggPerPortNP);
            return true;
        }

        // Focuser Settings
        if (FocuserSettingsNP.isNameMatch(name))
        {
            FocuserSettingsNP.update(values, names, n);

            setFocuserMaxSpeed(static_cast<unsigned>(FocuserSettingsNP[SETTING_MAX_SPEED].getValue()));
            setFocuserMicrostepping(static_cast<unsigned>(FocuserSettingsNP[SETTING_MICROSTEPPING].getValue()));
            setFocuserCurrentLimit(static_cast<unsigned>(FocuserSettingsNP[SETTING_CURRENT_LIMIT].getValue()));
            setFocuserHoldTorque(static_cast<bool>(FocuserSettingsNP[SETTING_HOLD_TORQUE].getValue()));

            FocuserSettingsNP.setState(IPS_OK);
            FocuserSettingsNP.apply();
            saveConfig(FocuserSettingsNP);
            return true;
        }

        // Focuser
        if (FI::processNumber(dev, name, values, names, n))
            return true;

        // Weather
        if (WI::processNumber(dev, name, values, names, n))
            return true;

        // Power Interface
        if (PI::processNumber(dev, name, values, names, n))
            return true;
    }
    return INDI::DefaultDevice::ISNewNumber(dev, name, values, names, n);
}

//-----------------------------------------------------------------------------
bool PPBADV3::ISNewText(const char * dev, const char * name, char * texts[], char * names[], int n)
{
    if (dev && !strcmp(dev, getDeviceName()))
    {
        // Power Interface (USB/Power labels)
        if (PI::processText(dev, name, texts, names, n))
            return true;
    }

    return INDI::DefaultDevice::ISNewText(dev, name, texts, names, n);
}


//////////////////////////////////////////////////////////////////////
/// Config
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
bool PPBADV3::saveConfigItems(FILE * fp)
{
    INDI::DefaultDevice::saveConfigItems(fp);
    FI::saveConfigItems(fp);
    WI::saveConfigItems(fp);
    PI::saveConfigItems(fp);

    AutoDewAggNP.save(fp);
    AutoDewAggPerPortNP.save(fp);
    FocuserSettingsNP.save(fp);
    PowerOnBootSP.save(fp);

    return true;
}


//////////////////////////////////////////////////////////////////////
/// Timer
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
void PPBADV3::TimerHit()
{
    if (!isConnected() || m_setupComplete == false)
    {
        SetTimer(getCurrentPollingPeriod());
        return;
    }

    if (updatePowerPortStatus())
    {
        updateAdjusterStatus();
        updatePowerConsumption();
        updateStepperStatus();
        updateUsbStatus();
        updatePowerReadings();
        updateWeather();
    }

    SetTimer(getCurrentPollingPeriod());
}


//////////////////////////////////////////////////////////////////////
/// Reboot
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
bool PPBADV3::reboot()
{
    return m_device->send({"PF"});
}


//////////////////////////////////////////////////////////////////////
/// Properties
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
bool PPBADV3::initProperties()
{
    INDI::DefaultDevice::initProperties();

    setDriverInterface(AUX_INTERFACE | FOCUSER_INTERFACE | WEATHER_INTERFACE | POWER_INTERFACE);

    // Focuser Interface
    FI::SetCapability(FOCUSER_CAN_ABS_MOVE |
                      FOCUSER_CAN_REL_MOVE |
                      FOCUSER_CAN_REVERSE  |
                      FOCUSER_CAN_SYNC     |
                      FOCUSER_CAN_ABORT);

    FI::initProperties(FOCUS_TAB);

    // Weather Interface
    WI::initProperties(ENVIRONMENT_TAB, ENVIRONMENT_TAB);
    addParameter("WEATHER_TEMPERATURE", "Temperature (C)", -15, 35, 15);
    addParameter("WEATHER_HUMIDITY", "Humidity %", 0, 100, 15);
    addParameter("WEATHER_DEWPOINT", "Dew Point (C)", 0, 100, 15);
    setCriticalParameter("WEATHER_TEMPERATURE");

    // Power Interface
    PI::SetCapability(POWER_HAS_DC_OUT | POWER_HAS_DEW_OUT | POWER_HAS_VARIABLE_OUT |
                      POWER_HAS_VOLTAGE_SENSOR | POWER_HAS_OVERALL_CURRENT |
                      POWER_HAS_LED_TOGGLE | POWER_HAS_AUTO_DEW | POWER_HAS_POWER_CYCLE | POWER_HAS_USB_TOGGLE);
    // 4 DC ports, 2 DEW ports, 1 Variable port (Boost), 2 Auto Dew ports (per-port), 6 USB ports
    PI::initProperties(POWER_TAB, POWER_PORT_COUNT, DEW_HEATER_COUNT, ADJUSTER_COUNT, DEW_HEATER_COUNT, USB_COUNT);

    // Set Variable port label
    PI::VariableChannelLabelsTP[0].setLabel("Adj Out");

    // Set Variable port voltage range
    // Port 0 = Buck-Boost (5-19V)
    PI::VariableChannelVoltsNP[0].setMinMax(5, 19);
    PI::VariableChannelVoltsNP[0].setValue(12);
    PI::VariableChannelVoltsNP[0].setStep(1);
    PI::VariableChannelVoltsNP[0].setFormat("%.1f");

    // Populate PI::USBPortLabelsTP with custom labels
    if (PI::USBPortLabelsTP.size() >= USB_COUNT)
    {
        char label[16];
        for (int i = 0; i < USB_COUNT; ++i)
        {
            snprintf(label, sizeof(label), "USB Port %d", i + 1);
            PI::USBPortLabelsTP[i].setLabel(label);
        }
    }

    addAuxControls();

    char name[32];
    char label[32];

    // Reboot
    RebootSP[0].fill("REBOOT", "Reboot Device", ISS_OFF);
    RebootSP.fill(getDeviceName(), "REBOOT_DEVICE", "Device", MAIN_CONTROL_TAB, IP_RW, ISR_ATMOST1, 60, IPS_IDLE);

    // Power Consumption
    PowerConsumptionNP[CONSUMPTION_AVG_AMPS].fill("CONSUMPTION_AVG_AMPS", "Avg. Amps", "%4.2f", 0, 999, 100, 0);
    PowerConsumptionNP[CONSUMPTION_AMP_HOURS].fill("CONSUMPTION_AMP_HOURS", "Amp Hours", "%4.2f", 0, 999, 100, 0);
    PowerConsumptionNP[CONSUMPTION_WATT_HOURS].fill("CONSUMPTION_WATT_HOURS", "Watt Hours", "%4.2f", 0, 999, 100, 0);
    PowerConsumptionNP.fill(getDeviceName(), "POWER_CONSUMPTION", "Consumption", MAIN_CONTROL_TAB, IP_RO, 60, IPS_IDLE);

    // Power on Boot
    // TODO: Initialize states with PS command result
    for (int i = 0; i < POWER_PORT_COUNT; ++i)
    {
        snprintf(name, sizeof(name), "POWER_PORT_%d", i + 1);
        snprintf(label, sizeof(label), "Power Port %d", i + 1);
        PowerOnBootSP[i].fill(name, label, ISS_ON);
    }
    PowerOnBootSP.fill(getDeviceName(), "POWER_ON_BOOT", "Power On Boot", POWER_TAB, IP_RW, ISR_NOFMANY, 60, IPS_IDLE);

    // Auto Dew Aggressiveness (Global)
    AutoDewAggNP[AUTO_DEW_AGG].fill("AUTO_DEW_AGG_VALUE", "Global (0-10)", "%.f", 0, 10, 1, 5);
    AutoDewAggNP.fill(getDeviceName(), "AUTO_DEW_AGG", "Auto Dew Agg", DEW_TAB, IP_RW, 60, IPS_IDLE);

    // Auto Dew Aggressiveness per Port
    for (int i = 0; i < DEW_HEATER_COUNT; ++i)
    {
        snprintf(name, sizeof(name), "AUTO_DEW_AGG_%d", i + 1);
        snprintf(label, sizeof(label), "Port %d (1-10)", i + 1);
        AutoDewAggPerPortNP[i].fill(name, label, "%.f", 1, 10, 1, 5);
    }
    AutoDewAggPerPortNP.fill(getDeviceName(), "AUTO_DEW_AGG_PER_PORT", "Per-Port Agg", DEW_TAB, IP_RW, 60, IPS_IDLE);

    // Focuser Settings
    FocuserSettingsNP[SETTING_MAX_SPEED].fill("SETTING_MAX_SPEED", "Max Speed", "%.f", 0, 1000, 100, 400);
    FocuserSettingsNP[SETTING_MICROSTEPPING].fill("SETTING_MICROSTEPPING", "Microstepping", "%.f", 1, 32, 1, 2);
    FocuserSettingsNP[SETTING_CURRENT_LIMIT].fill("SETTING_CURRENT_LIMIT", "Current Limit (mA)", "%.f", 0, 3000, 100, 1000);
    FocuserSettingsNP[SETTING_HOLD_TORQUE].fill("SETTING_HOLD_TORQUE", "Hold Torque (0/1)", "%.f", 0, 1, 1, 0);
    FocuserSettingsNP.fill(getDeviceName(), "FOCUSER_SETTINGS", "Settings", FOCUS_TAB, IP_RW, 60, IPS_IDLE);

    // Firmware
    FirmwareTP[FIRMWARE_VERSION].fill("VERSION", "Version", "NA");
    FirmwareTP[FIRMWARE_UPTIME].fill("UPTIME", "Uptime (s)", "NA");
    FirmwareTP.fill(getDeviceName(), "FIRMWARE_INFO", "Firmware", FIRMWARE_TAB, IP_RO, 60, IPS_IDLE);

    // Serial Connection
    // TODO: Who deletes m_serialConnection?
    m_device.emplace(getDeviceName());
    m_serialConnection = new Connection::Serial(this);
    m_serialConnection->registerHandshake([&]()
    {
        return handshake();
    });
    registerConnection(m_serialConnection);

    return true;
}

//-----------------------------------------------------------------------------
bool PPBADV3::updateProperties()
{
    INDI::DefaultDevice::updateProperties();

    if (isConnected())
    {
        // Setup Parameters
        updateFirmwareVersion();

        // Main Control
        defineProperty(PowerConsumptionNP);
        defineProperty(RebootSP);

        // Power
        defineProperty(PowerOnBootSP);

        // Dew
        defineProperty(AutoDewAggNP);
        defineProperty(AutoDewAggPerPortNP);

        // Focuser
        FI::updateProperties();
        defineProperty(FocuserSettingsNP);

        // Weather
        WI::updateProperties();

        // Power Interface
        PI::updateProperties();

        // Firmware
        defineProperty(FirmwareTP);

        m_setupComplete = true;
    }
    else
    {
        // Main Control
        deleteProperty(PowerConsumptionNP);
        deleteProperty(RebootSP);

        // Power
        deleteProperty(PowerOnBootSP);

        // Dew
        deleteProperty(AutoDewAggNP);
        deleteProperty(AutoDewAggPerPortNP);

        // Focuser
        FI::updateProperties();
        deleteProperty(FocuserSettingsNP);

        // Weather
        WI::updateProperties();

        // Power Interface
        PI::updateProperties();

        // Firmware
        deleteProperty(FirmwareTP);

        m_setupComplete = false;
    }

    return true;
}

} // namespace PegasusAstro