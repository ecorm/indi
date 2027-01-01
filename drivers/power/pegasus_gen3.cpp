/*******************************************************************************
  Copyright(c) 2027 Emile Cormier. All rights reserved.

  Common driver code for Pegasus Gen 3 power boxes.

  This is a derivative work of the pegasus_upb3 driver by Jasem Mutlaq.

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

#include "pegasus_gen3.h"

#include <charconv>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include <termios.h>

#include "connectionplugins/connectionserial.h"
#include "indilogger.h"

namespace PegasusAstro
{

namespace
{

//==============================================================================
// Property Update Helpers
//==============================================================================

// TODO: There already is a built-in convenience function.
// These may not be needed.

//------------------------------------------------------------------------------
template <typename P>
bool updateSwitch(P prop, bool state, unsigned index = 0, IPState status = IPS_OK)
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

//------------------------------------------------------------------------------
template <typename P, typename Range>
bool updateSwitches(P &prop, const Range &states, IPState status = IPS_OK)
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
        ++i;
    }
    if (changed)
    {
        prop.setState(status);
        prop.apply();
    }
    return changed;
}

//------------------------------------------------------------------------------
template <typename P, typename T>
bool updateNumber(P &prop, T value, unsigned index = 0, IPState status = IPS_OK)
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

//------------------------------------------------------------------------------
template <typename P, typename Range>
bool updateNumbers(P &prop, const Range &values, IPState status = IPS_OK)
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
        ++i;
    }
    if (changed)
    {
        prop.setState(status);
        prop.apply();
    }
    return changed;
}

//------------------------------------------------------------------------------
template <typename P, typename T>
bool updateText(P &prop, const T &text, unsigned index = 0, IPState status = IPS_OK)
{
    bool changed = false;
    if (prop[index].getText() != text)
    {
        prop[index].setText(text);
        changed = true;
    }
    if (changed)
    {
        prop.setState(status);
        prop.apply();
    }
    return changed;
}

//------------------------------------------------------------------------------
template <typename P, typename Range>
bool updateTexts(P &prop, const Range &texts, IPState status = IPS_OK)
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
        ++i;
    }
    if (changed)
    {
        prop.setState(status);
        prop.apply();
    }
    return changed;
}

} // anonymous namespace


//==============================================================================
// Message
//==============================================================================

//------------------------------------------------------------------------------
Message &Message::operator<<(bool flag)
{
    return *this << (flag ? '1' : '0');
}

//------------------------------------------------------------------------------
Message &Message::operator<<(char c)
{
    m_buffer += kDelimiter;
    m_buffer += c;
    return *this;
}

//------------------------------------------------------------------------------
Message &Message::operator<<(Decimal number)
{
    std::ostringstream oss;
    oss << std::setprecision(number.precision()) << number.value();
    m_buffer += kDelimiter;
    m_buffer += oss.str();
    return *this;
}

//------------------------------------------------------------------------------
Message &Message::operator<<(std::string_view sv)
{
    m_buffer += kDelimiter;
    m_buffer += sv;
    return *this;
}


//==============================================================================
// Parser
//==============================================================================

//------------------------------------------------------------------------------
Parser::Parser(const Message &response)
    : m_text(response.c_str(), response.size()),
      m_response(&response)
{
    if (nextText() != response.opcode())
        fail("mismatched command code");
}

//------------------------------------------------------------------------------
bool Parser::nextFlag()
{
    std::string_view token(nextText());
    if (token == "1")
        return true;
    if (token != "0")
        fail("invalid boolean field");
    return false;
}

//------------------------------------------------------------------------------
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

//------------------------------------------------------------------------------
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

//------------------------------------------------------------------------------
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

//------------------------------------------------------------------------------
void Parser::fail(std::string error)
{
    if (ok())
        m_error = std::move(error);
}


//==============================================================================
// Tty
//==============================================================================

//------------------------------------------------------------------------------
Tty::Tty(int portFD)
    : m_fd(portFD)
{
    m_buffer.reserve(kCapacity);
}

//------------------------------------------------------------------------------
void Tty::drain()
{
    // Consume any leftover read bytes from previous session.
    char buffer[MAXRBUF];
    int nbytes_read = 0;
    tty_read(m_fd, buffer, MAXRBUF, 0, &nbytes_read);
    tcflush(m_fd, TCIOFLUSH);
}

//------------------------------------------------------------------------------
int Tty::write(const Message &command)
{
    // From the PPBADV3 Command Reference:
    //
    //   Serial: input lines are limited to 79 characters. Extra characters are
    //   dropped and the first 79 are still executed.
    //
    // The message size is limited to 77 characters here to ensure that the
    // device interprets the \r\n line ending instead of dropping it.
    if (command.size() > kLineLimit)
    {
        errno = EMSGSIZE;
        return TTY_ERRNO;
    }

    int count = 0;
    tcflush(m_fd, TCIOFLUSH);
    m_buffer = command.view();
    m_buffer += "\r\n";
    return tty_write(m_fd, m_buffer.data(), m_buffer.size(), &count);
}

//------------------------------------------------------------------------------
int Tty::read(Message &response)
{
    m_buffer.resize(kCapacity);
    int count = 0;
    int status = tty_nread_section(m_fd, m_buffer.data(), m_buffer.size(), '\n', kTimeout, &count);
    tcflush(m_fd, TCIOFLUSH);
    if (status != TTY_OK)
    {
        m_buffer.clear();
        response.fail(status);
        return status;
    }

    if (count < 2)
    {
        m_buffer.clear();
        errno = ENOMSG;
        response.fail(TTY_ERRNO);
        return status;
    }

    // Strip line ending
    m_buffer.resize(count - 1);
    if (*(--m_buffer.end()) == '\r')
        m_buffer.resize(count - 2);

    response.assign(m_buffer);
    m_buffer.clear();
    return status;
}


//==============================================================================
// Link
//==============================================================================

//------------------------------------------------------------------------------
void Link::drain()
{
    if (m_tty)
        m_tty->drain();
}

//------------------------------------------------------------------------------
bool Link::send(const Message &command)
{
    LOGF_DEBUG("CMD <%s>", command.c_str());

    if (!m_tty)
        return failErrno(ENODEV);

    if (int status = m_tty->write(command); status != TTY_OK)
        return failTty(status);

    return true;
}

//------------------------------------------------------------------------------
Message Link::request(const Message &command)
{
    LOGF_DEBUG("CMD <%s>", command.c_str());

    Message response;
    response.setOpcode(command.opcode());

    if (!m_tty)
    {
        failErrno(ENODEV);
        return response.fail(TTY_ERRNO);
    }

    int status = TTY_OK;

    for (int i = 0; i < 2; i++)
    {
        status = m_tty->write(command);
        if (status != TTY_OK)
            continue;

        status = m_tty->read(response);
        if (status == TTY_OK)
            break;
    }

    if (status != TTY_OK)
    {
        failTty(status);
        return response.fail(status);
    }

    if (response == ">>")
    {
        failErrno(ENOTSUP);
        return response.fail(TTY_ERRNO);
    }

    LOGF_DEBUG("RES <%s>", response.c_str());
    return response;
}

//------------------------------------------------------------------------------
bool Link::failTty(int ttyErrorCode)
{
    char reason[256];
    tty_error_msg(ttyErrorCode, reason, sizeof(reason));
    LOGF_ERROR("Serial TTY error: %s", reason);
    return false;
}

//------------------------------------------------------------------------------
bool Link::failErrno(int errnoCode)
{
    errno = errnoCode;
    return failTty(TTY_ERRNO);
}

//------------------------------------------------------------------------------
bool Link::check(const Parser &p)
{
    if (!p.ok())
    {
        LOGF_WARN("Invalid <%s> response to <%s> command: %s",
                  p.response().c_str(), p.response().opcode().c_str(), p.error().c_str());
        return false;
    }
    return true;
}


//==============================================================================
// PowerConfig
//==============================================================================

uint32_t PowerConfig::capabilities() const
{
    uint32_t caps = PI::POWER_HAS_VOLTAGE_SENSOR | PI::POWER_HAS_OVERALL_CURRENT | PI::POWER_HAS_AUTO_DEW;

    if (dcPortCount > 0)
        caps |= PI::POWER_HAS_DC_OUT;
    if (dewHeaterCount > 0)
        caps |= PI::POWER_HAS_DEW_OUT;
    if (adjusters.size() > 0)
        caps |= PI::POWER_HAS_VARIABLE_OUT;
    if (usbPortCount > 0)
        caps |= PI::POWER_HAS_USB_TOGGLE;

    return caps;
}


//==============================================================================
// Power
//==============================================================================

//------------------------------------------------------------------------------
Power::PowerStatus::PowerStatus(const PowerConfig &config)
    : dcOn(config.dcPortCount),
      adjustableOn(config.adjusters.size()),
      dewLevel(config.dewHeaterCount)
{}

//------------------------------------------------------------------------------
void Power::PowerStatus::parse(Parser &in)
{
    // Response: PA:<port1Pct>:<port2Pct>:<port3Pct>:<port4Pct>:<dew1Pct>:<dew2Pct>:<boostOnOff>
    for (auto state : dcOn)
        state = in.nextInteger() != 0;
    in >> dewLevel >> adjustableOn;
}

//------------------------------------------------------------------------------
Power::AdjusterStatus::AdjusterStatus(unsigned adjusterCount)
    : voltage(adjusterCount),
      on(adjusterCount)
{}

//------------------------------------------------------------------------------
void Power::AdjusterStatus::parse(Parser &in)
{
    // Response: AJ:<boostVolts>:<boostOnOff>
    for (unsigned channel = 0; channel < voltage.size(); ++channel)
        in >> voltage.at(channel) >> on.at(channel);
}

//------------------------------------------------------------------------------
Power::UsbStatus::UsbStatus(unsigned usbPortCount)
    : on(usbPortCount)
{}

//------------------------------------------------------------------------------
void Power::UsbStatus::parse(Parser &in)
{
    // Response: UA:<U1>:<U2>:<U3>:<U4>:<U5>:<U6>
    in >> on;
}

//------------------------------------------------------------------------------
Power::Power(DeviceContext device, const Config &config)
    : INDI::PowerInterface(device.base()),
      m_config(config),
      m_device(device),
      m_powerStatus(config),
      m_adjusterStatus(config.adjusters.size()),
      m_usbStatus(config.usbPortCount),
      m_dcPowerOnBoot(config.dcPortCount),
      m_adjusterPowerOnBoot(config.adjusters.size()),
      m_usbPowerOnBoot(config.usbPortCount),
      m_perPortAutoDewAggr(config.dewHeaterCount)
{}

//------------------------------------------------------------------------------
void Power::init()
{
    initPowerInterface();
    initPowerOnBoot();
    initExtraDewSettings();
    initPwm();
    initUsbPowerOnBoot();
}

//------------------------------------------------------------------------------
void Power::updateProperties(bool connected)
{
    PI::updateProperties();

    if (connected)
    {
        m_device.defineProperty(m_dcPowerOnBoot);
        m_device.defineProperty(m_adjusterPowerOnBoot);
        m_device.defineProperty(m_globalAutoDewAggr);
        m_device.defineProperty(m_perPortAutoDewAggr);
        m_device.defineProperty(m_pwmFrequency);
        m_device.defineProperty(m_saveStartupDewLevels);
        m_device.defineProperty(m_usbPowerOnBoot);

        updatePowerOnBoot();
        updateAutoDewSettings();
        updateUsbPowerOnBoot();
        updatePwm();
    }
    else
    {
        m_device.deleteProperty(m_dcPowerOnBoot);
        m_device.deleteProperty(m_adjusterPowerOnBoot);
        m_device.deleteProperty(m_globalAutoDewAggr);
        m_device.deleteProperty(m_perPortAutoDewAggr);
        m_device.deleteProperty(m_pwmFrequency);
        m_device.deleteProperty(m_saveStartupDewLevels);
        m_device.deleteProperty(m_usbPowerOnBoot);
    }
}

//------------------------------------------------------------------------------
void Power::save(FILE *fp)
{
    PI::saveConfigItems(fp);
}

//------------------------------------------------------------------------------
bool Power::onSwitch(SwitchEvent &ev)
{
    return processSwitchForPowerOnBoot(ev) ||
           processSwitchForPersistDewLevels(ev) ||
           processSwitchForUsbPowerOnBoot(ev) ||
           PI::processSwitch(ev.deviceName, ev.propertyName, ev.states, ev.names, ev.count);
}

//------------------------------------------------------------------------------
bool Power::onNumber(NumberEvent &ev)
{
    return processNumberForAutoDew(ev) ||
           processNumberForPwmFreq(ev) ||
           PI::processNumber(ev.deviceName, ev.propertyName, ev.values, ev.names, ev.count);
}

//------------------------------------------------------------------------------
bool Power::onText(TextEvent &ev)
{
    return PI::processText(ev.deviceName, ev.propertyName, ev.texts, ev.names, ev.count);
}

//------------------------------------------------------------------------------
bool Power::onTick()
{
    if (!updatePowerPortStatus())
        return false;

    updateAdjusterStatus();
    updatePowerReadings();
    updateUsbStatus();
    return true;
}

//------------------------------------------------------------------------------
void Power::initPowerInterface()
{
    // Power Interface
    PI::SetCapability(m_config.capabilities() | POWER_HAS_POWER_CYCLE);

    PI::initProperties(PI::POWER_TAB, m_config.dcPortCount, m_config.dewHeaterCount, m_config.adjusters.size(),
                       m_config.dewHeaterCount, m_config.usbPortCount);

    // Set Variable port labels and settings
    for (unsigned channel = 0; channel < m_config.adjusters.size(); ++channel)
    {
        const auto &config = m_config.adjusters[channel];

        PI::VariableChannelsSP[channel].setLabel(config.label);
        PI::VariableChannelLabelsTP[channel].setLabel(config.label);
        PI::VariableChannelVoltsNP[channel].setLabel(config.label);

        PI::VariableChannelVoltsNP[channel].setMinMax(config.min, config.max);
        PI::VariableChannelVoltsNP[channel].setValue(config.initial);
        PI::VariableChannelVoltsNP[channel].setStep(config.step);
        PI::VariableChannelVoltsNP[channel].setFormat(config.format);
    }

    // Populate PI::USBPortLabelsTP with labels
    for (unsigned channel = 0; channel < m_config.usbPortCount; ++channel)
        PI::USBPortLabelsTP[channel].setLabel("USB Port " + std::to_string(channel + 1));
}

//------------------------------------------------------------------------------
bool Power::updatePowerPortStatus()
{
    if (auto outcome = m_device.poll(m_powerStatus); outcome.has_value())
        return *outcome;

    updateSwitches(PowerChannelsSP, m_powerStatus.dcOn);

    updateSwitches(VariableChannelsSP, m_powerStatus.adjustableOn);

    for (unsigned channel = 0; channel < m_powerStatus.dewLevel.size(); ++channel)
    {
        unsigned level = m_powerStatus.dewLevel.at(channel);
        bool on = level > 0;

        DewChannelsSP[channel].setState(on ? ISS_ON : ISS_OFF);

        // The device does not expose an on/off command for the dew ports. To
        // turn off a dew port in manual mode, a 0% duty cyle command is sent.
        // So when the device reports a 0% duty cycle, treat that as "off" and
        // don't clobber the current duty cycle property.
        if (on)
            DewChannelDutyCycleNP[channel].setValue(level);
    }
    DewChannelsSP.setState(IPS_OK);
    DewChannelsSP.apply();

    return true;
}

//------------------------------------------------------------------------------
bool Power::SetPowerPort(size_t port, bool enabled)
{
    return setDcEnabled(port, enabled);
}

//------------------------------------------------------------------------------
bool Power::setDcEnabled(unsigned channel, bool on)
{
    return m_device.control({"P", channel}, on ? 100u : 0u);
}

//------------------------------------------------------------------------------
void Power::updateAdjusterStatus()
{
    if (m_config.adjusters.empty())
        return;

    if (auto outcome = m_device.poll(m_adjusterStatus); outcome.has_value())
        return;

    // updatePowerPortStatus() already updates the adjustable on/off states
    updateNumbers(VariableChannelVoltsNP, m_adjusterStatus.voltage);
}

//------------------------------------------------------------------------------
bool Power::SetVariablePort(size_t port, bool enabled, double voltage)
{
    // The device does not support fractional voltages.
    double truncatedVoltage = std::trunc(voltage);

    // If a fractional voltage was passed in, force an update of the VariableChannelVoltsNP
    // property so that the user sees that the actual voltage is not fractional.
    if (voltage != truncatedVoltage)
        m_device.link().forget("AJ");

    unsigned integralVolts = static_cast<unsigned>(truncatedVoltage);

    // The device sometimes drops out when emitting successive PJ voltage commands.
    // Query the existing voltage before changing it.
    std::optional<unsigned> currentVoltage;
    std::optional<bool> currentEnabled;
    if (m_device.query(m_adjusterStatus))
    {
        currentVoltage = m_adjusterStatus.voltage.at(port);
        currentEnabled = m_adjusterStatus.on.at(port);
    }

    bool ok = true;
    if (integralVolts != currentVoltage)
        ok = setAdjusterVoltage(port, integralVolts);

    // Don't proceed with enabling the port if setting the voltage failed.
    if (enabled && !ok)
        return false;

    if (enabled != currentEnabled)
        ok = setAdjusterEnabled(port, enabled) && ok;

    return ok;
}

//------------------------------------------------------------------------------
bool Power::setAdjusterVoltage(unsigned channel, unsigned voltage)
{
    if (channel != 0u || voltage <= 1u)
        return false;
    return m_device.control("PJ", voltage);
}

//------------------------------------------------------------------------------
bool Power::setAdjusterEnabled(unsigned channel, bool enabled)
{
    if (channel != 0u)
        return false;
    return m_device.control("PJ", enabled);
}

//------------------------------------------------------------------------------
void Power::initPowerOnBoot()
{
    // TODO: For UPBv3, the 'PS' command stores the current port states to FRAM.
    // The switches need to be read-only and another momentary switch needs to
    // provided to save the port states as power-on-boot.

    for (unsigned channel = 0; channel < m_config.dcPortCount; ++channel)
    {
        std::string port = std::to_string(channel + 1);
        m_dcPowerOnBoot[channel].fill("POWER_PORT_" + port, "Power Port " + port, ISS_ON);
    }

    m_dcPowerOnBoot.fill(m_device.name(), "POWER_ON_BOOT", "Power On Boot", POWER_TAB, IP_RW, ISR_NOFMANY, 60, IPS_IDLE);

    for (unsigned channel = 0; channel < m_config.adjusters.size(); ++channel)
    {
        std::string port = std::to_string(channel + 1);
        m_adjusterPowerOnBoot[channel].fill("VARIABLE_PORT_" + port, m_config.adjusters[channel].label, ISS_ON);
    }

    m_adjusterPowerOnBoot.fill(m_device.name(), "VARIABLE_POWER_ON_BOOT", "Power On Boot", VARIABLE_TAB,
                               IP_RW, ISR_NOFMANY, 60, IPS_IDLE);
}

//------------------------------------------------------------------------------
void Power::updatePowerOnBoot()
{
    struct PowerOnBoot
    {
        std::vector<bool> on;

        PowerOnBoot(const Config &config) : on(config.dcPortCount + config.adjusters.size()) {}

        constexpr const char *opcode() { return "PS"; }

        void parse(Parser &in)
        {
            // Response: PS:1<P1><P2><P3><P4><Boost>
            std::string mask;
            in >> mask;
            if (mask.size() != on.size() + 1)
                return in.fail("invalid mask in response");
            auto digit = ++mask.begin();
            for (auto flag : on)
                flag = *digit++ != '0';
        }
    };

    PowerOnBoot info(m_config);
    bool ok = m_device.query(info);

    if (ok)
    {
        unsigned pos = 0;

        for (unsigned channel = 0; channel < m_config.dcPortCount; ++channel)
            m_dcPowerOnBoot[channel].setState(info.on[pos++] ? ISS_ON : ISS_OFF);

        for (unsigned channel = 0; channel < m_config.adjusters.size(); ++channel)
            m_adjusterPowerOnBoot[channel].setState(info.on[pos++] ? ISS_ON : ISS_OFF);
    }

    m_dcPowerOnBoot.setState(ok ? IPS_OK : IPS_ALERT);
    m_dcPowerOnBoot.apply();

    m_adjusterPowerOnBoot.setState(ok ? IPS_OK : IPS_ALERT);
    m_adjusterPowerOnBoot.apply();
}

//------------------------------------------------------------------------------
bool Power::processSwitchForPowerOnBoot(SwitchEvent &ev)
{
    bool matchesDc = m_dcPowerOnBoot.isNameMatch(ev.propertyName);
    bool matchesAdjuster = m_adjusterPowerOnBoot.isNameMatch(ev.propertyName);

    if (!matchesDc && !matchesAdjuster)
        return false;

    // PS command takes a decimal digit bit mask: 1<P1><P2><P3><P4><Boost>
    std::string mask("1");

    if (matchesDc)
    {
        for (int channel = 0; channel < ev.count; ++channel)
            mask += (ev.states[channel] ? '1' : '0');

        for (unsigned channel = 0; channel < m_config.adjusters.size(); ++channel)
            mask += (m_adjusterPowerOnBoot[channel].getState() == ISS_ON ? '1' : '0');

    }
    else
    {
        for (unsigned channel = 0; channel < m_config.dcPortCount; ++channel)
            mask += (m_dcPowerOnBoot[channel].getState() == ISS_ON ? '1' : '0');

        for (int channel = 0; channel < ev.count; ++channel)
            mask += (ev.states[channel] ? '1' : '0');
    }

    bool ok = m_device.control("PS", mask);

    INDI::PropertySwitch &property = matchesDc ? m_dcPowerOnBoot : m_adjusterPowerOnBoot;
    property.update(ev.states, ev.names, ev.count);
    property.setState(ok ? IPS_OK : IPS_ALERT);
    property.apply();

    return true;
}

//------------------------------------------------------------------------------
bool Power::CyclePower()
{
    LOG_INFO("Cycling power ports...");
    bool ok = doCyclePower();

    if (ok)
        LOG_INFO("Cycling completed");
    else
        LOG_WARN("Errors occurred during port power cycling. Please try again.");

    return ok;
}

//------------------------------------------------------------------------------
bool Power::doCyclePower()
{
    // Query which ports are currently on.
    if (!m_device.query(m_powerStatus))
        return false;

    // Turn off all power ports
    bool ok = true;
    for (unsigned channel = 0; channel < m_config.dcPortCount; ++channel)
        ok = setDcEnabled(channel, false) && ok;

    // Turn off all adjustable voltage ports
    for (unsigned channel = 0; channel < m_config.adjusters.size(); ++channel)
        ok = setAdjusterEnabled(channel, false) && ok;

    // Delay. Suspending the thread isn't pretty, but it has the advantage of
    // preventing the client from altering the port states while a power cycle
    // is in progress.
    usleep(m_config.powerCycleMsDelay * 1000u);

    // Turn on only the power ports that were previously on.
    for (unsigned channel = 0; channel < m_config.dcPortCount; ++channel)
    {
        if (m_powerStatus.dcOn[channel])
            ok = setDcEnabled(channel, true) && ok;
    }

    // Turn on only the adjustable voltage ports that were previously on.
    for (unsigned channel = 0; channel < m_config.adjusters.size(); ++channel)
    {
        if (m_powerStatus.adjustableOn[channel])
            ok = setAdjusterEnabled(channel, true) && ok;
    }

    return ok;
}

//------------------------------------------------------------------------------
bool Power::SetLEDEnabled(bool enabled)
{
    return m_device.control("PL", enabled);
}

//------------------------------------------------------------------------------
void Power::updatePowerReadings()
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

    PowerReadings info;
    if (auto outcome = m_device.poll(info); outcome.has_value())
        return;

    updateNumbers(PowerSensorsNP, info.values);
}

//------------------------------------------------------------------------------
void Power::initExtraDewSettings()
{
    // Global Dew Aggressiveness
    m_globalAutoDewAggr[0].fill("AUTO_DEW_AGG_VALUE", "Global (1-10)", "%.f", 1, 10, 1, 8);
    m_globalAutoDewAggr.fill(m_device.name(), "AUTO_DEW_AGG", "Auto Dew Agg", DEW_TAB, IP_RW, 60, IPS_IDLE);

    // Per-Port Dew Aggressiveness
    for (unsigned i = 0; i < m_config.dewHeaterCount; ++i)
    {
        std::string port = std::to_string(i + 1);
        m_perPortAutoDewAggr[i].fill("AUTO_DEW_AGG_" + port, "Port " + port + " (0-10)", "%.f", 0, 10, 1, 8);
    }

    m_perPortAutoDewAggr.fill(m_device.name(), "AUTO_DEW_AGG_PER_PORT", "Per-Port Agg", DEW_TAB, IP_RW, 60, IPS_IDLE);

    // Dew Levels On Boot
    m_saveStartupDewLevels[0].fill("SAVE_DEW_BOOT_LEVELS", "Save Boot Values");
    m_saveStartupDewLevels.fill(m_device.name(), "STARTUP_DEW_LEVELS", "Startup Dew Levels",
                                DEW_TAB, IP_WO, ISR_ATMOST1, 60, IPS_IDLE);

}

//------------------------------------------------------------------------------
void Power::updateAutoDewSettings()
{
    {
        unsigned globalAggressiveness = 0;
        bool ok = m_device.query("DA", globalAggressiveness);
        if (ok)
            m_globalAutoDewAggr[0].setValue(globalAggressiveness);
        m_globalAutoDewAggr.setState(ok ? IPS_OK : IPS_ALERT);
        m_globalAutoDewAggr.apply();
    }

    {
        std::vector<unsigned> perPortAggresseiveness(m_config.dewHeaterCount);
        bool ok = m_device.query("DAP", perPortAggresseiveness);
        if (ok)
        {
            for (unsigned channel = 0; channel < m_config.dewHeaterCount; ++channel)
                m_perPortAutoDewAggr[channel].setValue(perPortAggresseiveness.at(channel));
        }
        m_perPortAutoDewAggr.setState(ok ? IPS_OK : IPS_ALERT);
        m_perPortAutoDewAggr.apply();
    }
}

//------------------------------------------------------------------------------
bool Power::SetDewPort(size_t port, bool enabled, double dutyCycle)
{
    int percent = static_cast<int>(dutyCycle);
    return m_device.control({"D", port}, enabled ? percent : 0u);
}

//------------------------------------------------------------------------------
bool Power::SetAutoDewEnabled(size_t port, bool enabled)
{
    // Per-port autodew: ADW1:<0|1>, ADW2:<0|1>
    return m_device.control({"ADW", port}, enabled);
}

//------------------------------------------------------------------------------
bool Power::processNumberForAutoDew(NumberEvent &ev)
{
    // Auto Dew Aggressiveness (Global)
    if (m_globalAutoDewAggr.isNameMatch(ev.propertyName))
    {
        // Setting the global level also sets the per-channel levels, all
        // stored in FRAM.
        unsigned aggressiveness = ev.values[0];
        if (m_device.control("DA", aggressiveness))
        {
            // The device stores the aggressiveness in its FRAM.
            m_globalAutoDewAggr[0].setValue(aggressiveness);
            m_globalAutoDewAggr.setState(IPS_OK);

            // Setting the global level also sets the per-channel levels in the
            // device, all stored in FRAM.
            for (unsigned channel = 0; channel < m_config.dewHeaterCount; ++channel)
                m_perPortAutoDewAggr[channel].setValue(aggressiveness);
            m_perPortAutoDewAggr.setState(IPS_OK);
            m_perPortAutoDewAggr.apply();
        }
        else
        {
            m_globalAutoDewAggr.setState(IPS_ALERT);
        }
        m_globalAutoDewAggr.apply();
        return true;
    }

    // Auto Dew Aggressiveness per Port
    if (m_perPortAutoDewAggr.isNameMatch(ev.propertyName))
    {
        if (ev.count < int(m_config.dewHeaterCount))
            return true;

        bool ok = true;
        for (unsigned channel = 0; channel < m_config.dewHeaterCount; ++channel)
        {
            // The device stores the aggressiveness in its FRAM.
            unsigned aggressiveness = ev.values[channel];
            if (m_device.control({"DA", channel}, aggressiveness))
                m_perPortAutoDewAggr[channel].setValue(aggressiveness);
            else
                ok = false;
        }

        m_perPortAutoDewAggr.setState(ok ? IPS_OK : IPS_ALERT);
        m_perPortAutoDewAggr.apply();
        return true;
    }

    return false;
}

//------------------------------------------------------------------------------
bool Power::processSwitchForPersistDewLevels(SwitchEvent &ev)
{
    if (!m_saveStartupDewLevels.isNameMatch(ev.propertyName))
        return false;

    if (ev.states[0] == ISS_OFF)
        return true;

    m_saveStartupDewLevels.setState(IPS_BUSY);
    Message response = m_device.link().request("DSTR");
    bool ok = response == "DSTR:1";
    m_saveStartupDewLevels.setState(ok ? IPS_OK : IPS_ALERT);
    m_saveStartupDewLevels[0].setState(ISS_OFF);
    m_saveStartupDewLevels.apply();

    if (!ok && response.ok())
        LOGF_WARN("Invalid response <%s> to <DSTR> command", response.c_str());

    return true;
}

//------------------------------------------------------------------------------
void Power::initPwm()
{
    m_pwmFrequency[0].fill("PWM_FREQ_VALUE", "Frequency (Hz)", "%.f", 0, 30000, 1000, 3000);
    m_pwmFrequency.fill(m_device.name(), "PWM_FREQ", "PWM", DEW_TAB, IP_RW, 60, IPS_IDLE);
}

//------------------------------------------------------------------------------
void Power::updatePwm()
{
    unsigned frequency = 0;
    bool ok = m_device.query("AFREQ", frequency);

    if (ok)
        m_pwmFrequency[0].setValue(frequency);

    m_pwmFrequency.setState(ok ? IPS_OK : IPS_ALERT);
    m_pwmFrequency.apply();
}

//------------------------------------------------------------------------------
bool Power::processNumberForPwmFreq(NumberEvent &ev)
{
    if (!m_pwmFrequency.isNameMatch(ev.propertyName))
        return false;

    unsigned frequency = ev.values[0];
    bool ok = m_device.control("AFREQ", frequency);
    if (ok)
        m_pwmFrequency[0].setValue(frequency);
    m_pwmFrequency.setState(ok ? IPS_OK : IPS_ALERT);
    m_pwmFrequency.apply();
    return true;
}

//------------------------------------------------------------------------------
bool Power::SetUSBPort(size_t port, bool enabled)
{
    return m_device.control({"U", port}, enabled);
}

//------------------------------------------------------------------------------
void Power::initUsbPowerOnBoot()
{
    // TODO: For UPBv3, the 'US' command stores the current port states to FRAM.
    // The switches need to be read-only and another momentary switch needs to
    // provided to save the port states as power-on-boot.

    for (unsigned channel = 0; channel < m_config.usbPortCount; ++channel)
    {
        std::string port = std::to_string(channel + 1);
        m_usbPowerOnBoot[channel].fill("USB_PORT_" + port, "USB Port " + port, ISS_ON);
    }

    m_usbPowerOnBoot.fill(m_device.name(), "USB_POWER_ON_BOOT", "Power On Boot", USB_TAB, IP_RW, ISR_NOFMANY, 60, IPS_IDLE);
}

//------------------------------------------------------------------------------
void Power::updateUsbPowerOnBoot()
{
    struct UsbPowerOnBoot
    {
        std::vector<bool> on;

        UsbPowerOnBoot(const Config &config) : on(config.usbPortCount) {}

        constexpr const char *opcode() { return "US"; }

        void parse(Parser &in)
        {
            // Response: US:1<U1><U2><U3><U4><U5><U6>
            std::string mask;
            in >> mask;
            if (mask.size() != on.size() + 1)
                return in.fail("invalid mask in response");
            auto digit = ++mask.begin();
            for (auto flag : on)
                flag = *digit++ != '0';
        }
    };

    UsbPowerOnBoot info(m_config);
    bool ok = m_device.query(info);

    if (ok)
    {
        for (unsigned channel = 0; channel < m_config.usbPortCount; ++channel)
            m_usbPowerOnBoot[channel].setState(info.on[channel] ? ISS_ON : ISS_OFF);
    }

    m_usbPowerOnBoot.setState(ok ? IPS_OK : IPS_ALERT);
    m_usbPowerOnBoot.apply();
}

//------------------------------------------------------------------------------
void Power::updateUsbStatus()
{
    // TODO: UPB3 code remarks that "USB data may not always be available".

    if (m_config.usbPortCount == 0)
        return;

    if (auto outcome = m_device.poll(m_usbStatus); outcome.has_value())
        return;

    updateSwitches(PI::USBPortSP, m_usbStatus.on);
    return;
}

//------------------------------------------------------------------------------
bool Power::processSwitchForUsbPowerOnBoot(SwitchEvent &ev)
{
    if (!m_usbPowerOnBoot.isNameMatch(ev.propertyName))
        return false;

    // US command takes a decimal digit bit mask: 1<U1><U2><U3><U4><U5><U6>
    std::string mask("1");

    for (int channel = 0; channel < ev.count; ++channel)
        mask += (ev.states[channel] ? '1' : '0');

    bool ok = m_device.control("US", mask);

    m_usbPowerOnBoot.update(ev.states, ev.names, ev.count);
    m_usbPowerOnBoot.setState(ok ? IPS_OK : IPS_ALERT);
    m_usbPowerOnBoot.apply();

    return true;
}


//==============================================================================
// Focuser
//==============================================================================

//------------------------------------------------------------------------------
Focuser::Focuser(DeviceContext device)
    : INDI::FocuserInterface(device.base()),
      m_device(device)
{}

//------------------------------------------------------------------------------
IPState Focuser::MoveAbsFocuser(uint32_t targetTicks)
{
    return m_device.control("SM", targetTicks) ? IPS_BUSY : IPS_ALERT;
}

//------------------------------------------------------------------------------
IPState Focuser::MoveRelFocuser(FocusDirection dir, uint32_t ticks)
{
    // The device does not echo a leading positive sign in its response.
    int32_t signedTicks = (dir == FOCUS_INWARD) ? -int32_t(ticks) : int32_t(ticks);
    return m_device.control("SG", signedTicks) ? IPS_BUSY : IPS_ALERT;
}

//------------------------------------------------------------------------------
bool Focuser::AbortFocuser()
{
    Message response = m_device.link().request("SH");
    return response == "SH:1";
}

//------------------------------------------------------------------------------
bool Focuser::ReverseFocuser(bool enabled)
{
    return m_device.control("SR", enabled);
}

//------------------------------------------------------------------------------
bool Focuser::SyncFocuser(uint32_t ticks)
{
    return m_device.control("SC", ticks);
}

//------------------------------------------------------------------------------
bool Focuser::SetFocuserBacklash(int32_t steps)
{
    // PPBADV3 doesn't have explicit backlash command in documentation
    // TODO: Handle this in software
    INDI_UNUSED(steps);
    LOG_WARN("Focuser backlash is not supported");
    return true;
}

//------------------------------------------------------------------------------
bool Focuser::SetFocuserBacklashEnabled(bool enabled)
{
    // PPBADV3 doesn't have explicit backlash command in documentation
    INDI_UNUSED(enabled);
    LOG_WARN("Focuser backlash is not supported");
    return true;
}

//------------------------------------------------------------------------------
void Focuser::init()
{
    m_settings[kMaxSpeed    ].fill("SETTING_MAX_SPEED",     "Max Speed (steps/s)", "%.f", 50,  2000,  50,  200);
    m_settings[kMicrosteps  ].fill("SETTING_MICROSTEPPING", "Microstepping",       "%.f",  1,    32,   1,    2);
    m_settings[kCurrentLimit].fill("SETTING_CURRENT_LIMIT", "Current Limit (mA)",  "%.f", 50,  1500,  50, 1000);
    m_settings[kHoldTorque  ].fill("SETTING_HOLD_TORQUE",   "Hold Torque (0/1)",   "%.f",  0,     1,   1,    0);
    m_settings.fill(getDeviceName(), "FOCUSER_SETTINGS", "Settings", FOCUS_TAB, IP_RW, 60, IPS_IDLE);

    // Focuser Interface
    FI::SetCapability(FOCUSER_CAN_ABS_MOVE | FOCUSER_CAN_REL_MOVE | FOCUSER_CAN_REVERSE  | FOCUSER_CAN_SYNC |
                      FOCUSER_CAN_ABORT);
    FI::initProperties(FOCUS_TAB);
}

//------------------------------------------------------------------------------
void Focuser::updateProperties(bool connected)
{
    FI::updateProperties();

    if (connected)
        m_device.defineProperty(m_settings);
    else
        m_device.deleteProperty(m_settings);
}

//------------------------------------------------------------------------------
bool Focuser::onSwitch(SwitchEvent &ev)
{
    return FI::processSwitch(ev.deviceName, ev.propertyName, ev.states, ev.names, ev.count);
}

//------------------------------------------------------------------------------
bool Focuser::onNumber(NumberEvent &ev)
{
    return processNumberForSettings(ev) ||
           FI::processNumber(ev.deviceName, ev.propertyName, ev.values, ev.names, ev.count);
}

//------------------------------------------------------------------------------
bool Focuser::onTick()
{
    updateStepperStatus();
    return true;
}

//------------------------------------------------------------------------------
void Focuser::save(FILE *fp)
{
    FI::saveConfigItems(fp);
}

//------------------------------------------------------------------------------
void Focuser::updateSettings()
{
    std::array<std::uint32_t, kItemCount> settings;
    auto setting = settings.begin();
    bool ok = true;
    ok = m_device.query("SS", *setting++);
    ok = m_device.query("MSTEP", *setting++) and ok;
    ok = m_device.query("MCUR", *setting++) and ok;
    ok = m_device.query("MHLD", *setting++) and ok;

    if (ok)
        updateNumbers(m_settings, settings);

    m_settings.setState(ok ? IPS_OK : IPS_ALERT);
    m_settings.apply();
}

//------------------------------------------------------------------------------
void Focuser::updateStepperStatus()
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

    StepperStatus info;
    if (auto outcome = m_device.poll(info); outcome.has_value())
        return;

    bool positionChanged = info.position != FocusAbsPosNP[0].getValue();
    if (positionChanged)
        FI::FocusAbsPosNP[0].setValue(info.position);

    if (FocusAbsPosNP.getState() == IPS_BUSY && !info.isRunning)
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

    if (info.isReversed != FocusReverseSP[INDI::BaseDevice::INDI_ENABLED].getState())
    {
        FI::FocusReverseSP[INDI::BaseDevice::INDI_ENABLED].setState(info.isReversed ? ISS_ON : ISS_OFF);
        FI::FocusReverseSP[INDI::BaseDevice::INDI_DISABLED].setState(info.isReversed ? ISS_OFF : ISS_ON);
        FI::FocusReverseSP.apply();
    }
}

//------------------------------------------------------------------------------
bool Focuser::processNumberForSettings(NumberEvent &ev)
{
    if (!m_settings.isNameMatch(ev.propertyName))
        return false;

    m_settings.update(ev.values, ev.names, ev.count);

    m_device.control("SS",    static_cast<unsigned>(m_settings[kMaxSpeed    ].getValue()));
    m_device.control("MSTEP", static_cast<unsigned>(m_settings[kMicrosteps  ].getValue()));
    m_device.control("MCUR",  static_cast<unsigned>(m_settings[kCurrentLimit].getValue()));
    m_device.control("MHLD",  static_cast<bool    >(m_settings[kHoldTorque  ].getValue()));

    m_settings.setState(IPS_OK);
    m_settings.apply();

    return true;
}


//==============================================================================
// Weather
//==============================================================================

//------------------------------------------------------------------------------
Weather::Weather(DeviceContext device)
    : INDI::WeatherInterface(device.base()),
      m_device(device)
{}

//------------------------------------------------------------------------------
IPState Weather::updateWeather()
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

    EnvironmentReadings info;
    if (auto outcome = m_device.poll(info); outcome.has_value())
        return *outcome ? IPS_OK : IPS_ALERT;

    if (info.sensorOk)
    {
        WI::setParameterValue("WEATHER_TEMPERATURE", info.temperature);
        WI::setParameterValue("WEATHER_HUMIDITY", info.humidity);
        WI::setParameterValue("WEATHER_DEWPOINT", info.sensorOk);

        if (WI::syncCriticalParameters())
            WI::critialParametersLP.apply();
    }

    WI::ParametersNP.setState(info.sensorOk ? IPS_OK : IPS_ALERT);
    WI::ParametersNP.apply();
    return info.sensorOk ? IPS_OK : IPS_ALERT;
}

//------------------------------------------------------------------------------
void Weather::init()
{
    WI::initProperties(kGroupLabel, kGroupLabel);
    addParameter("WEATHER_TEMPERATURE", "Temperature (C)", -15,  35, 15);
    addParameter("WEATHER_HUMIDITY",    "Humidity %",        0, 100, 15);
    addParameter("WEATHER_DEWPOINT",    "Dew Point (C)",     0, 100, 15);
    setCriticalParameter("WEATHER_TEMPERATURE");
}

//------------------------------------------------------------------------------
void Weather::updateProperties(bool)
{
    WI::updateProperties();
}

//------------------------------------------------------------------------------
bool Weather::onSwitch(SwitchEvent &ev)
{
    return WI::processSwitch(ev.deviceName, ev.propertyName, ev.states, ev.names, ev.count);
}

//------------------------------------------------------------------------------
bool Weather::onNumber(NumberEvent &ev)
{
    return WI::processNumber(ev.deviceName, ev.propertyName, ev.values, ev.names, ev.count);
}

//------------------------------------------------------------------------------
void Weather::save(FILE *fp)
{
    WI::saveConfigItems(fp);
}


//==============================================================================
// System
//==============================================================================

//------------------------------------------------------------------------------
System::System(DeviceContext device)
    : m_device(device)
{}

//------------------------------------------------------------------------------
void System::init()
{
    m_reboot[0].fill("REBOOT", "Reboot Device", ISS_OFF);
    m_reboot.fill(m_device.name(), "REBOOT_DEVICE", "Device", MAIN_CONTROL_TAB, IP_RW, ISR_ATMOST1, 60, IPS_IDLE);

    m_info[kFirmware].fill("FIRMWARE", "Firmware", "N/A");
    m_info[kSerial].fill("SERIAL", "Serial", "N/A");
    m_info[kRevision].fill("REVISION", "Revision", "N/A");
    m_info[kUptime].fill("UPTIME", "Uptime (s)", "N/A");
    m_info.fill(m_device.name(), "DEVICE_INFO", "Information", kDeviceGroupTab, IP_RO, 60, IPS_IDLE);

    m_consumption[kAvgAmps  ].fill("CONSUMPTION_AVG_AMPS",   "Avg. Amps",  "%4.2f", 0, 999, 100, 0);
    m_consumption[kAmpHours ].fill("CONSUMPTION_AMP_HOURS",  "Amp-Hours",  "%4.2f", 0, 999, 100, 0);
    m_consumption[kWattHours].fill("CONSUMPTION_WATT_HOURS", "Watt-Hours", "%4.2f", 0, 999, 100, 0);
    m_consumption.fill(m_device.name(), "POWER_CONSUMPTION", "Consumption", kDeviceGroupTab, IP_RO, 60, IPS_IDLE);
}

//------------------------------------------------------------------------------
void System::updateProperties(bool connected, const std::string &deviceIdentifier)
{
    if (connected)
    {
        m_device.defineProperty(m_info);
        m_device.defineProperty(m_consumption);
        m_device.defineProperty(m_reboot);

        updateDeviceInfo(deviceIdentifier);
    }
    else
    {
        m_device.deleteProperty(m_info);
        m_device.deleteProperty(m_consumption);
        m_device.deleteProperty(m_reboot);
    }
}

//------------------------------------------------------------------------------
bool System::onSwitch(SwitchEvent &event)
{
    if (!m_reboot.isNameMatch(event.propertyName))
        return false;

    auto getDeviceName = [&event]() { return event.deviceName; };
    LOG_INFO("Rebooting device...");

    bool ok = m_device.link().send("PF");
    m_reboot.setState(ok ? IPS_OK : IPS_ALERT);
    m_reboot.apply();
    return true;
}

//------------------------------------------------------------------------------
void System::onTick()
{
    updateConsumption();
}

//------------------------------------------------------------------------------
void System::updateDeviceInfo(const std::string &deviceIdentifier)
{
    // Device id format: PPBADV3_A1B2C3_A
    //   serial = PPBADV3A1B2C3
    //   revision = A

    // Serial
    std::string serial;
    std::string_view id(deviceIdentifier);
    auto pos1 = id.find('_');
    if (pos1 != 0 && pos1 != std::string_view::npos)
        serial += id.substr(0, pos1);
    auto pos2 = id.find('_', ++pos1);
    if (pos2 != pos1 && pos2 != std::string_view::npos)
        serial += id.substr(pos1, pos2 - pos1);
    if (!serial.empty())
        m_info[kSerial].setText(serial);

    // Revision
    std::string revision(id.substr(++pos2));
    if (!revision.empty())
        m_info[kRevision].setText(revision);

    // Firmware
    // Response: PV:<version>
    m_info.setState(IPS_BUSY);
    std::string version;
    bool ok = m_device.query("PV", version);
    if (ok)
    {
        LOGF_INFO("Detected firmware %s", version.c_str());
        m_info[kFirmware].setText(version);
    }

    m_info.setState(ok ? IPS_OK : IPS_ALERT);
    m_info.apply();
}

//------------------------------------------------------------------------------
void System::updateConsumption()
{
    struct PowerConsumption
    {
        std::array<float, kConsumptionItemCount> stats = {0};
        std::string uptime;

        constexpr const char *opcode() { return "PC"; }

        void parse(Parser &in)
        {
            // Response: PC:<avgAmps>:<ampHours>:<wattHours>:<uptimeSeconds>
            in >> stats >> uptime;
        }
    };

    PowerConsumption info;
    if (auto outcome = m_device.poll(info); outcome.has_value())
        return;

    updateNumbers(m_consumption, info.stats);
    m_info[kUptime].setText(info.uptime);
    m_info.apply();
}


//==============================================================================
// Device
//==============================================================================

//------------------------------------------------------------------------------
Device::Device(const Config &config) :
    INDI::DefaultDevice(),
    m_config(config),
    m_deviceName("Pegasus " + config.deviceName),
    m_contextProvider(this),
    m_power(DeviceContext{this, m_contextProvider, m_link}, config.power),
    m_focuser(DeviceContext{this, m_contextProvider, m_link}),
    m_weather(DeviceContext{this, m_contextProvider, m_link}),
    m_system(DeviceContext{this, m_contextProvider, m_link})
{
    setVersion(config.driverVersionMajor, config.driverVersionMinor);
}

//------------------------------------------------------------------------------
const char * Device::getDefaultName()
{
    return m_deviceName.c_str();
}

//------------------------------------------------------------------------------
bool Device::handshake()
{
    m_deviceId.clear();
    m_tty.emplace(m_serialConnection->getPortFD());
    m_link.setDeviceName(getDeviceName());
    m_link.connect(&m_tty.value());

    Message response = m_link.request("P#");

    // Check device identification
    if (response.view().find("PPBADV3") == std::string_view::npos)
    {
        LOG_ERROR("Device not recognized as PPBADV3. Please check connection.");
        return false;
    }

    m_deviceId = response.view();
    m_setupComplete = false;
    return true;
}


//------------------------------------------------------------------------------
bool Device::ISNewSwitch(const char * dev, const char * name, ISState * states, char * names[], int n)
{
    if (dev && std::string_view(dev) == getDeviceName())
    {
        SwitchEvent event{dev, name, states, names, n};

        if (m_power.onSwitch(event))
            return true;
        if (m_focuser.onSwitch(event))
            return true;
        if (m_weather.onSwitch(event))
            return true;
        if (m_system.onSwitch(event))
            return true;
    }

    return DefaultDevice::ISNewSwitch(dev, name, states, names, n);
}

//------------------------------------------------------------------------------
bool Device::ISNewNumber(const char * dev, const char * name, double values[], char * names[], int n)
{
    if (dev && std::string_view(dev) == getDeviceName())
    {
        NumberEvent event{dev, name, values, names, n};

        if (m_power.onNumber(event))
            return true;
        if (m_focuser.onNumber(event))
            return true;
        if (m_weather.onNumber(event))
            return true;
    }

    return INDI::DefaultDevice::ISNewNumber(dev, name, values, names, n);
}

//------------------------------------------------------------------------------
bool Device::ISNewText(const char * dev, const char * name, char * texts[], char * names[], int n)
{
    if (dev && std::string_view(dev) == getDeviceName())
    {
        TextEvent event{dev, name, texts, names, n};
        if (m_power.onText(event)) // USB/Power labels
            return true;
    }

    return INDI::DefaultDevice::ISNewText(dev, name, texts, names, n);
}

//------------------------------------------------------------------------------
bool Device::saveConfigItems(FILE * fp)
{
    INDI::DefaultDevice::saveConfigItems(fp);
    m_power.save(fp);
    m_focuser.save(fp);
    m_weather.save(fp);
    return true;
}

//------------------------------------------------------------------------------
void Device::TimerHit()
{
    if (!isConnected() || m_setupComplete == false)
    {
        SetTimer(getCurrentPollingPeriod());
        return;
    }

    if (m_power.onTick())
    {
        m_focuser.onTick();
        m_system.onTick();
    }

    SetTimer(getCurrentPollingPeriod());
}

//------------------------------------------------------------------------------
bool Device::initProperties()
{
    INDI::DefaultDevice::initProperties();

    setDriverInterface(AUX_INTERFACE | FOCUSER_INTERFACE | WEATHER_INTERFACE | POWER_INTERFACE);

    addAuxControls();

    m_power.init();
    m_focuser.init();
    m_weather.init();
    m_system.init();

    // Serial Connection
    // TODO: Who deletes m_serialConnection?
    m_serialConnection = new Connection::Serial(this);
    m_serialConnection->registerHandshake([&]()
    {
        return handshake();
    });
    registerConnection(m_serialConnection);

    return true;
}

//------------------------------------------------------------------------------
bool Device::updateProperties()
{
    INDI::DefaultDevice::updateProperties();

    bool connected = isConnected();

    m_power.updateProperties(connected);
    m_focuser.updateProperties(connected);
    m_weather.updateProperties(connected);
    m_system.updateProperties(connected, m_deviceId);

    m_setupComplete = isConnected();

    return true;
}


} // namespace PegasusAstro
