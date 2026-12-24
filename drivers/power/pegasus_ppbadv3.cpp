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

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <memory>
#include <regex>
#include <termios.h>
#include <cstring>
#include <string>
#include <sys/ioctl.h>
#include <math.h>

static constexpr const int PEGASUS_LEN = 128;

//////////////////////////////////////////////////////////////////////
/// Message
//////////////////////////////////////////////////////////////////////

class PegasusPPBADV3::Message
{
public:
    Message() = default;

    template <typename... Args>
    explicit Message(const char *fmtOrCmd, Args &&...args)
    {
        if constexpr (sizeof...(Args) == 0)
        {
            strncpy(m_buffer.data(), fmtOrCmd, m_capacity + 1);
            m_size = strlen(fmtOrCmd);
        }
        else
        {
            m_size = snprintf(m_buffer.data(), m_capacity + 1, fmtOrCmd, std::forward<Args>(args)...);
        }

        m_buffer[m_size] = '\n';
    }

    bool ok() const { return m_size != 0; }

    unsigned size() const { return m_size; }

    static constexpr unsigned capacity() { return m_capacity; }

    const char *c_str() const { return m_buffer.data(); }

    char *data() { return m_buffer.data(); }

    void finish(int bytesRead)
    {
        auto end = std::remove_if(m_buffer.begin(), m_buffer.begin() + bytesRead,
                                  [](char c) { return std::isspace(c); });
        m_size = std::distance(m_buffer.begin(), end);
        m_buffer[m_size] = '\0';
    }

    bool operator==(const char *str) const { return strncmp(c_str(), str, m_size) == 0; }

    bool operator!=(const char *str) const { return strncmp(c_str(), str, m_size) != 0; }

    bool operator==(const Message& rhs) const { return strncmp(c_str(), rhs.c_str(), m_size) == 0; }

    bool operator!=(const Message& rhs) const { return strncmp(c_str(), rhs.c_str(), m_size) != 0; }

private:
    // Device line limit is 79 characters. Add an extra character in buffer for
    // newline and another for nul terminator.
    static constexpr unsigned m_capacity = 79;
    std::array<char, m_capacity + 2> m_buffer = {0};
    unsigned m_size = 0; // Size excludes newline
};


// class PegasusPPBADV3::Tty
// {
//     public:
//         explicit Tty(int timeout) : m_timeout(timeout) {}


//     private:
//         int m_timeout;
//         int m_port;
// };


//-----------------------------------------------------------------------------
PegasusPPBADV3::PowerStatus::PowerStatus() = default;

//-----------------------------------------------------------------------------
PegasusPPBADV3::PowerStatus::PowerStatus(const std::vector<std::string>& powerReport)
{
    // Power Aggregate (PA) report fields:
    // [0]=PA, [1-4]=Power ports PWM, [5-6]=Dew PWM, [7]=Boost

    if (powerReport.size() < POWER_REPORT_SIZE)
        return;

    auto field = ++powerReport.begin();

    for (unsigned i = 0; i < powerDutyCycle.size(); ++i)
        powerDutyCycle[i] = std::stoul(*field++);

    for (unsigned i = 0; i < dewDutyCycle.size(); ++i)
        dewDutyCycle[i] = std::stoul(*field++);

    for (unsigned i = 0; i < adjustableEnabled.size(); ++i)
        adjustableEnabled[i] = std::stoul(*field++) != 0;
};


//-----------------------------------------------------------------------------
// We declare an auto pointer to PegasusPPBADV3.
//-----------------------------------------------------------------------------
static std::unique_ptr<PegasusPPBADV3> ppbadv3(new PegasusPPBADV3());


//-----------------------------------------------------------------------------
PegasusPPBADV3::PegasusPPBADV3() : INDI::DefaultDevice(),
    INDI::FocuserInterface(this),
    INDI::WeatherInterface(this),
    INDI::PowerInterface(this)
{
    setVersion(1, 0);

    lastSensorData.reserve(POWER_REPORT_SIZE);
    lastPowerData.reserve(POWER_PORT_COUNT + 1);
    lastStepperData.reserve(8);
    lastAutoDewData.reserve(DEW_HEATER_COUNT + 1);
}

//-----------------------------------------------------------------------------
const char * PegasusPPBADV3::getDefaultName()
{
    return "Pegasus PPBADV3";
}

//////////////////////////////////////////////////////////////////////
/// Handshake
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::Handshake()
{
    char response[PEGASUS_LEN] = {0};
    int nbytes_read = 0;
    PortFD = serialConnection->getPortFD();

    LOG_DEBUG("CMD <P#>");

    if (isSimulation())
    {
        snprintf(response, PEGASUS_LEN, "PPBADV3_A1B2C3_A");
        nbytes_read = 10;
    }
    else
    {
        int tty_rc = 0, nbytes_written = 0;
        char command[PEGASUS_LEN] = {0};

        // Consume any leftover read bytes from previous session.
        tty_read(PortFD, response, PEGASUS_LEN, 0, &nbytes_read);

        tcflush(PortFD, TCIOFLUSH);
        strncpy(command, "P#\n", PEGASUS_LEN);
        if ( (tty_rc = tty_write_string(PortFD, command, &nbytes_written)) != TTY_OK)
        {
            char errorMessage[MAXRBUF];
            tty_error_msg(tty_rc, errorMessage, MAXRBUF);
            LOGF_ERROR("Serial write error: %s", errorMessage);
            return false;
        }

        // Try first with carriage return as the stop character
        if ( (tty_rc = tty_nread_section(PortFD, response, PEGASUS_LEN, stopChar, 1, &nbytes_read)) != TTY_OK)
        {
            // Try newline as the stop character
            if (tty_rc == TTY_OVERFLOW || tty_rc == TTY_TIME_OUT)
            {
                tcflush(PortFD, TCIOFLUSH);
                tty_write_string(PortFD, command, &nbytes_written);
                stopChar = '\n';
                tty_rc = tty_nread_section(PortFD, response, PEGASUS_LEN, stopChar, 1, &nbytes_read);
            }

            if (tty_rc != TTY_OK)
            {
                char errorMessage[MAXRBUF];
                tty_error_msg(tty_rc, errorMessage, MAXRBUF);
                LOGF_ERROR("Serial read error: %s", errorMessage);
                return false;
            }
        }

        cleanupResponse(response);
        tcflush(PortFD, TCIOFLUSH);
    }

    LOGF_DEBUG("RES <%s>", response);

    setupComplete = false;

    // Check for PPBADV3 identification
    if (strstr(response, "PPBADV3") == nullptr)
    {
        LOG_ERROR("Device not recognized as PPBAv3. Please check connection.");
        return false;
    }

    return true;
}

//////////////////////////////////////////////////////////////////////
/// Control Methods
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::setPowerEnabled(uint8_t port, uint8_t value)
{
    Message cmd("P%d:%d", port + 1, value);
    return sendRequest(cmd) == cmd;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::setPowerLEDEnabled(bool enabled)
{
    Message cmd("PL:%d", enabled ? 1 : 0);
    return sendRequest(cmd) == cmd;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::setAdjustableVoltage(uint8_t port, uint8_t voltage)
{
    if (port != 0 || voltage <= 1)
        return false;
    Message cmd("PJ:%d", voltage);
    return sendRequest(cmd) == cmd;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::setAdjustableEnabled(uint8_t port, bool enabled)
{
    if (port != 0)
        return false;
    Message cmd("PJ:%d", enabled ? 1 : 0);
    return sendRequest(cmd) == cmd;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::setAutoDewEnabled(uint8_t port, bool enabled)
{
    // Per-port autodew: ADW1:<0|1>, ADW2:<0|1>
    Message cmd("ADW%d:%d", port + 1, enabled ? 1 : 0);
    return sendRequest(cmd) == cmd;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::setGlobalAutoDewAgg(uint8_t value)
{
    Message cmd("DA:%d", value);
    return sendRequest(cmd) == cmd;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::setAutoDewAgg(double values[], int n)
{
    if (n < DEW_HEATER_COUNT)
        return false;

    for (int i=0; i<DEW_HEATER_COUNT; ++i)
    {
        Message cmd("DA%d:%.f", i + 1, values[i]);
        if (sendRequest(cmd) != cmd)
            return false;
    }
    return true;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::setDewDutyCycle(uint8_t id, int percent)
{
    Message cmd("D%d:%d", id, percent);
    return sendRequest(cmd) == cmd;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::setUSBPortEnabled(uint8_t port, bool enabled)
{
    Message cmd("U%d:%d", port + 1, enabled ? 1 : 0);
    return sendRequest(cmd) == cmd;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::setFocuserMaxSpeed(uint16_t maxSpeed)
{
    Message cmd("SS:%d", maxSpeed);
    return sendRequest(cmd) == cmd;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::setFocuserMicrostepping(uint8_t value)
{
    Message cmd("MSTEP:%d", value);
    return sendRequest(cmd) == cmd;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::setFocuserCurrentLimit(uint16_t value)
{
    Message cmd("MCUR:%d", value);
    return sendRequest(cmd) == cmd;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::setFocuserHoldTorque(bool enabled)
{
    Message cmd("MHLD:%d", enabled ? 1 : 0);
    return sendRequest(cmd) == cmd;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::setPowerOnBoot(ISState *states, int n)
{
    // PS command takes a decimal digit bit mask: 1<P1><P2><P3><P4><Boost>
    static_assert(POWER_PORT_COUNT == 4);
    int p1 = n >= 1 ? states[0] : 1;
    int p2 = n >= 2 ? states[1] : 1;
    int p3 = n >= 3 ? states[2] : 1;
    int p4 = n >= 4 ? states[3] : 1;
    int boost = n >= 5 ? states[4] : 1;

    Message cmd("PS:1%d%d%d%d%d", p1, p2, p3, p4, boost);
    return sendRequest(cmd) == cmd;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::getPowerOnBoot()
{
    // UPBv3 stores power states, we'll read them during getSensorData
    return true;
}


//////////////////////////////////////////////////////////////////////
/// Setup & Data Methods
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::setupParams()
{
    sendFirmware();
    return true;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::sendFirmware()
{
    Message response = sendRequest(Message("PV"));
    if (!response.ok())
        return false;

    LOGF_INFO("Detected firmware %s", response.c_str());
    FirmwareTP[FIRMWARE_VERSION].setText(response.c_str());
    FirmwareTP.apply();
    return true;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::getSensorData()
{
    std::vector<std::string> fields;
    if (!getPowerStatusFields(fields))
        return false;

    if (fields == lastSensorData)
        return true;

    PowerStatus status(fields);

    // Update power port states (P1-P4)
    bool changed = false;
    for (unsigned i=0; i<status.powerDutyCycle.size(); ++i)
    {
        if (status.powerDutyCycle[i] != lastPowerStatus.powerDutyCycle[i])
        {
            PI::PowerChannelsSP[i].setState((status.powerDutyCycle[i] > 0) ? ISS_ON : ISS_OFF);
            changed = true;
        }
    }
    if (changed)
        PI::PowerChannelsSP.apply();

    // Update dew heaters level (D1-D2) - PWM values 0-100
    changed = false;
    for (unsigned i=0; i<status.dewDutyCycle.size(); ++i)
    {
        if (status.dewDutyCycle[i] != lastPowerStatus.dewDutyCycle[i])
        {
            PI::DewChannelDutyCycleNP[i].setValue(status.dewDutyCycle[i]);
            changed = true;
        }
    }
    if (changed)
        PI::DewChannelDutyCycleNP.apply();

    // Update adjustable output states
    changed = false;
    for (unsigned i=0; i<status.adjustableEnabled.size(); ++i)
    {
        if (status.adjustableEnabled != lastPowerStatus.adjustableEnabled)
        {
            PI::VariableChannelsSP[i].setState(status.adjustableEnabled[i] ? ISS_ON : ISS_OFF);
            changed = true;
        }
    }
    if (changed)
        PI::VariableChannelsSP.apply();

    lastSensorData = std::move(fields);
    lastPowerStatus = status;
    return true;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::getPowerStatusFields(std::vector<std::string>& fields)
{
    Message response = sendRequest(Message("PA"));
    if (!response.ok())
        return false;

    // PA response format: PA:<P1>:<P2>:<P3>:<P4>:<Dew1>:<Dew2>:<Boost>
    // Total: 8 fields (PA + 7 values)
    std::vector<std::string> result = split(response.c_str(), ":");
    if (result.size() < POWER_REPORT_SIZE || result[0] != "PA")
    {
        LOGF_WARN("Received wrong number (%i) of power status items (%s).", result.size(), response.c_str());
        return false;
    }

    fields = std::move(result);
    return true;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::getAdjusterData()
{
    Message response = sendRequest(Message("AJ"));
    if (!response.ok())
        return false;

    // PC response format: AJ:<volts>:<enabled>
    std::vector<std::string> result = split(response.c_str(), ":");
    if (result.size() < 3)
    {
        LOGF_WARN("Received wrong number (%i) of adjuster data (%s).", result.size(), response.c_str());
        return false;
    }

    if (result == lastAdjusterData)
        return true;

    VariableChannelVoltsNP[0].setValue(std::stod(result[1]));
    VariableChannelVoltsNP.setState(IPS_OK);
    VariableChannelVoltsNP.apply();

    lastAdjusterData = result;
    return true;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::getPowerData()
{
    Message response = sendRequest(Message("PC"));
    if (!response.ok())
        return false;

    // PC response format: PC:<avgAmps>:<ampHours>:<wattHours>:<uptimeSeconds>
    std::vector<std::string> result = split(response.c_str(), ":");
    if (result.size() < 4) // TODO: Fix off-by-one bug in UPB3 driver
    {
        LOGF_WARN("Received wrong number (%i) of power data (%s).", result.size(), response.c_str());
        return false;
    }

    if (result == lastPowerData)
        return true;

    PowerConsumptionNP[CONSUMPTION_AVG_AMPS].setValue(std::stod(result[1]));
    PowerConsumptionNP[CONSUMPTION_AMP_HOURS].setValue(std::stod(result[2]));
    PowerConsumptionNP[CONSUMPTION_WATT_HOURS].setValue(std::stod(result[3]));
    PowerConsumptionNP.setState(IPS_OK);
    PowerConsumptionNP.apply();

    if (result.size() >= 5)
    {
        FirmwareTP[FIRMWARE_UPTIME].setText(result[4].c_str());
        FirmwareTP.apply();
    }

    lastPowerData = result;
    return true;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::getStepperData()
{
    Message response = sendRequest(Message("SA"));
    if (!response.ok())
        return false;

    // SA response format:
    // SA:<position>:<isRunning>:<dir>:<maxSpeed>:<microsteps>:<rmsCurrent_mA>:<ihold>
    std::vector<std::string> result = split(response.c_str(), ":");
    if (result.size() < 4)
    {
        LOGF_WARN("Received wrong number (%i) of stepper data (%s). Retrying...", result.size(), response.c_str());
        return false;
    }

    if (result == lastStepperData)
        return true;

    FocusAbsPosNP[0].setValue(std::stoi(result[1]));
    focusMotorRunning = (std::stoi(result[2]) != 0);

    if (FocusAbsPosNP.getState() == IPS_BUSY && focusMotorRunning == false)
    {
        FocusAbsPosNP.setState(IPS_OK);
        FocusRelPosNP.setState(IPS_OK);
        FocusAbsPosNP.apply();
        FocusRelPosNP.apply();
    }
    else if (stepperUpdated(result, 1))
        FocusAbsPosNP.apply();

    FocusReverseSP[INDI_ENABLED].setState((std::stoi(result[3]) == 1) ? ISS_ON : ISS_OFF);
    FocusReverseSP[INDI_DISABLED].setState((std::stoi(result[3]) == 1) ? ISS_OFF : ISS_ON);

    if (stepperUpdated(result, 3))
        FocusReverseSP.apply();

    lastStepperData = result;
    return true;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::getAutoDewData()
{
    Message response = sendRequest(Message("PD"));
    if (!response.ok())
        return false;

    std::vector<std::string> result = split(response.c_str(), ":");
    if (result.size() < 2)
        return true;  // AutoDew data may not always be available
    if (result == lastAutoDewData)
        return true;

    lastAutoDewData = result;
    return true;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::getUSBStatus()
{
    Message response = sendRequest(Message("UA"));
    if (!response.ok())
        return false;

    // UA response format: UA:USB1:USB2:USB3:USB4:USB5:USB6
    // Total: 7 fields (UA + 6 USB port statuses)
    std::vector<std::string> result = split(response.c_str(), ":");
    if (result.size() <= USB_COUNT)
        return true;  // USB data may not always be available

    // Update USB port statuses (0 = off, 1 = on)
    bool changed = false;
    for (size_t i = 0; i < USB_COUNT && i < PI::USBPortSP.size(); i++)
    {
        auto newState = (std::stoi(result[i + 1]) == 1) ? ISS_ON : ISS_OFF;
        if (PI::USBPortSP[i].getState() != newState)
        {
            PI::USBPortSP[i].setState(newState);
            changed = true;
        }
    }

    if (changed)
        PI::USBPortSP.apply();

    return true;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::getInputVoltageCurrentData()
{
    Message response = sendRequest(Message("VR"));
    if (!response.ok())
        return false;

    // VR response format: VR:<volts>:<amps>:<powerW>
    std::vector<std::string> result = split(response.c_str(), ":");
    if (result.size() < 3)
        return true;  // VR data may not always be available

    // Check if data changed
    if (result == lastVRData)
        return true;

    // Update PowerSensorsNP from PowerInterface
    // The power read from the device is in integer format, so let's instead
    // calculate it using the P=VI formula so that we have greater precision.
    double voltage = std::stod(result[1]);
    double current = std::stod(result[2]);
    double power = voltage * current;

    PI::PowerSensorsNP[PI::SENSOR_VOLTAGE].setValue(voltage);
    PI::PowerSensorsNP[PI::SENSOR_CURRENT].setValue(current);
    PI::PowerSensorsNP[PI::SENSOR_POWER].setValue(power);
    PI::PowerSensorsNP.setState(IPS_OK);
    PI::PowerSensorsNP.apply();

    lastVRData = result;
    return true;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::getEnvironmentalData()
{
    Message response = sendRequest(Message("ES"));
    if (!response.ok())
        return false;

    std::vector<std::string> result = split(response.c_str(), ":");
    // ES response format: ES:<temp>:<humidity>:<dewpoint>:<sensor ok>
    if (result.size() < 5)
    {
        return true;  // ES data may not always be available
    }

    // Check if data changed
    if (result == lastESData)
        return true;

    bool isSensorOk = std::stod(result[4]);
    if (isSensorOk)
    {
        // Update Weather parameters
        WI::setParameterValue("WEATHER_TEMPERATURE", std::stod(result[1]));
        WI::setParameterValue("WEATHER_HUMIDITY", std::stod(result[2]));
        WI::setParameterValue("WEATHER_DEWPOINT", std::stod(result[3]));

        if (WI::syncCriticalParameters())
            WI::critialParametersLP.apply();
    }

    WI::ParametersNP.setState(isSensorOk ? IPS_OK : IPS_ALERT);
    WI::ParametersNP.apply();

    lastESData = result;
    return true;
}


//////////////////////////////////////////////////////////////////////
/// PowerInterface Implementation
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::SetPowerPort(size_t port, bool enabled)
{
    // Port numbers are 0-based in interface, device expects 1-based (P1-P4)
    // Set to 100% PWM if enabled, 0% if disabled
    return setPowerEnabled(port, enabled ? 100 : 0);
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::SetDewPort(size_t port, bool enabled, double dutyCycle)
{
    int percent = static_cast<int>(dutyCycle);
    return setDewDutyCycle(port + 1, enabled ? percent : 0);
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::SetVariablePort(size_t port, bool enabled, double voltage)
{
    // The device does not support fractional voltages.
    double truncatedVoltage = std::trunc(voltage);

    // If a fractional voltage was passed in, force an update of the VariableChannelVoltsNP
    // property so that the user sees that the actual voltage is not fractional.
    if (voltage != truncatedVoltage)
        lastAdjusterData.clear();

    // The device sometimes drops out when emitting successive PJ voltage commands. Prevent
    // emitting redundant PJ commands if things haven't changed.
    auto volts = static_cast<uint8_t>(truncatedVoltage);
    auto& lastVolts = lastAdjustableVolts[port];
    if (volts != lastVolts)
    {
        lastVolts.reset();
        if (setAdjustableVoltage(port, volts))
            lastVolts = volts;
        else
            return false;
    }

    auto& lastEnabled = lastAdjustableEnabledState[port];
    if (enabled != lastEnabled)
    {
        lastAdjustableEnabledState[port].reset();
        if (setAdjustableEnabled(port, enabled))
            lastAdjustableEnabledState[port] = enabled;
        else
            return false;
    }

    return true;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::SetLEDEnabled(bool enabled)
{
    return setPowerLEDEnabled(enabled);
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::SetAutoDewEnabled(size_t port, bool enabled)
{
    return setAutoDewEnabled(port + 1, enabled);
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::CyclePower()
{
    std::vector<std::string> fields;
    if (!getPowerStatusFields(fields))
    {
        LOG_WARN("Power status query failed; cannot cycle power outputs.");
        return false;
    }

    PowerStatus status(fields);
    bool ok = true;

    // Turn off only the power ports that are on
    for (unsigned i = 0; i < status.powerDutyCycle.size(); ++i)
    {
        if (status.powerDutyCycle[i] != 0)
            ok = setPowerEnabled(i, 0) && ok;
    }

    // Turn off only the adjustable ports that are on
    for (unsigned i = 0; i < status.adjustableEnabled.size(); ++i)
    {
        if (status.adjustableEnabled[i])
            ok = setAdjustableEnabled(i, false) && ok;
    }

    // Short delay
    // TODO: Use timer instead of blocking thread?
    usleep(500000); // 500ms

    // Turn on only the power ports that were previously on
    for (unsigned i = 0; i < status.powerDutyCycle.size(); ++i)
    {
        if (status.powerDutyCycle[i] != 0)
            ok = setPowerEnabled(i, status.powerDutyCycle[i]) && ok;
    }

    // Turn on only the adjustable ports that were previously on
    for (unsigned i = 0; i < status.adjustableEnabled.size(); ++i)
    {
        if (status.adjustableEnabled[i])
            ok = setAdjustableEnabled(i, true) && ok;
    }

    return ok;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::SetUSBPort(size_t port, bool enabled)
{
    return setUSBPortEnabled(port, enabled);
}


//////////////////////////////////////////////////////////////////////
/// FocuserInterface Implementation
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
IPState PegasusPPBADV3::MoveAbsFocuser(uint32_t targetTicks)
{
    Message command("SM:%u", targetTicks);
    Message response = sendRequest(command);
    return response == command ? IPS_BUSY : IPS_ALERT;
}

//-----------------------------------------------------------------------------
IPState PegasusPPBADV3::MoveRelFocuser(FocusDirection dir, uint32_t ticks)
{
    // The device does not echo a leading positive sign in its response.
    int32_t signedTicks = (dir == FOCUS_INWARD) ? -int32_t(ticks) : int32_t(ticks);
    Message command("SG:%d", signedTicks);
    Message response = sendRequest(command);
    return response == command ? IPS_BUSY : IPS_ALERT;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::AbortFocuser()
{
    Message response = sendRequest(Message("SH"));
    return response == "SH:1";
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::ReverseFocuser(bool enabled)
{
    Message command("SR:%d", enabled ? 1 : 0);
    return sendRequest(command) == command;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::SyncFocuser(uint32_t ticks)
{
    Message command("SC:%u", ticks ? 1 : 0);
    return sendRequest(command) == command;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::SetFocuserBacklash(int32_t steps)
{
    // PPBADV3 doesn't have explicit backlash command in documentation
    // This would need to be handled in software
    INDI_UNUSED(steps);
    LOG_WARN("Focuser backlash is not supported");
    return true;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::SetFocuserBacklashEnabled(bool enabled)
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
bool PegasusPPBADV3::ISNewSwitch(const char * dev, const char * name, ISState * states, char * names[], int n)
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
bool PegasusPPBADV3::ISNewNumber(const char * dev, const char * name, double values[], char * names[], int n)
{
    if (dev && !strcmp(dev, getDeviceName()))
    {
        // Auto Dew Aggressiveness (Global)
        if (AutoDewAggNP.isNameMatch(name))
        {
            if (setGlobalAutoDewAgg(static_cast<uint8_t>(values[0])))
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
            if (setAutoDewAgg(values, n))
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

            setFocuserMaxSpeed(static_cast<uint16_t>(FocuserSettingsNP[SETTING_MAX_SPEED].getValue()));
            setFocuserMicrostepping(static_cast<uint8_t>(FocuserSettingsNP[SETTING_MICROSTEPPING].getValue()));
            setFocuserCurrentLimit(static_cast<uint16_t>(FocuserSettingsNP[SETTING_CURRENT_LIMIT].getValue()));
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
bool PegasusPPBADV3::ISNewText(const char * dev, const char * name, char * texts[], char * names[], int n)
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
bool PegasusPPBADV3::saveConfigItems(FILE * fp)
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
void PegasusPPBADV3::TimerHit()
{
    if (!isConnected() || setupComplete == false)
    {
        SetTimer(getCurrentPollingPeriod());
        return;
    }

    if (getSensorData())
    {
        getAdjusterData();
        getPowerData();
        getStepperData();
        getUSBStatus();
        getInputVoltageCurrentData();
        getEnvironmentalData();
    }

    SetTimer(getCurrentPollingPeriod());
}


//////////////////////////////////////////////////////////////////////
/// Command Processing
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
PegasusPPBADV3::Message PegasusPPBADV3::sendMessage(const Message &command, bool needsResponse)
{
    LOGF_DEBUG("CMD <%s>", command.c_str());

    if (isSimulation())
    {
        // Simulation responses will be added incrementally
        if (command == "PV")
            return Message("PV:1.1");
        else
            return command;
    }

    int status = 0;

    for (int i = 0; i < 2; i++)
    {
        int nbytes_written = 0;
        tcflush(PortFD, TCIOFLUSH);
        status = tty_write(PortFD, command.c_str(), command.size() + sizeof('\n'), &nbytes_written);
        if (status != TTY_OK)
            continue;

        if (!needsResponse)
        {
            tcflush(PortFD, TCIOFLUSH);
            return command;
        }

        Message response;
        int nbytes_read = 0;
        status = tty_nread_section(PortFD, response.data(), response.capacity(), '\n', PEGASUS_TIMEOUT, &nbytes_read);
        tcflush(PortFD, TCIOFLUSH);
        if (status != TTY_OK || nbytes_read < 2)
            continue;

        response.finish(nbytes_read);
        LOGF_DEBUG("RES <%s>", response.c_str());
        return response;
    }

    if (status != TTY_OK)
    {
        char errorMessage[MAXRBUF];
        tty_error_msg(status, errorMessage, MAXRBUF);
        LOGF_ERROR("Serial error: %s", errorMessage);
    }

    return Message();
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::sendCommand(const Message &command)
{
    return sendMessage(command, false).ok();
}

//-----------------------------------------------------------------------------
PegasusPPBADV3::Message PegasusPPBADV3::sendRequest(const Message& command)
{
    return sendMessage(command, true);
}

//-----------------------------------------------------------------------------
void PegasusPPBADV3::cleanupResponse(char *response)
{
    std::string s(response);
    s.erase(std::remove_if(s.begin(), s.end(),
                           [](unsigned char x)
    {
        return std::isspace(x);
    }), s.end());
    snprintf(response, PEGASUS_LEN, "%s", s.c_str());
}

//-----------------------------------------------------------------------------
std::vector<std::string> PegasusPPBADV3::split(const std::string &input, const std::string &regex)
{
    // passing -1 as the submatch index parameter performs splitting
    std::regex re(regex);
    std::sregex_token_iterator
    first{input.begin(), input.end(), re, -1},
          last;
    return {first, last};
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::sensorUpdated(const std::vector<std::string> &result, uint8_t start, uint8_t count)
{
    if (lastSensorData.empty())
        return true;

    uint8_t end = start + count;
    for (uint8_t index = start; index < end; index++)
    {
        if (index >= lastSensorData.size() || result[index] != lastSensorData[index])
            return true;
    }

    return false;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::stepperUpdated(const std::vector<std::string> &result, uint8_t index)
{
    if (lastStepperData.empty())
        return true;

    return index >= lastStepperData.size() || result[index] != lastStepperData[index];
}


//////////////////////////////////////////////////////////////////////
/// Reboot
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::reboot()
{
    return sendCommand(Message("PF"));
}


//////////////////////////////////////////////////////////////////////
/// Properties
//////////////////////////////////////////////////////////////////////

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::initProperties()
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
    PI::initProperties(POWER_TAB, POWER_PORT_COUNT, DEW_HEATER_COUNT, ADJUSTABLE_COUNT, DEW_HEATER_COUNT, USB_COUNT);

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
        for (int i=0; i<USB_COUNT; ++i)
        {
            snprintf(label, sizeof(label), "USB Port %d", i+1);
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
    for (int i=0; i<POWER_PORT_COUNT; ++i)
    {
        snprintf(name, sizeof(name), "POWER_PORT_%d", i+1);
        snprintf(label, sizeof(label), "Power Port %d", i+1);
        PowerOnBootSP[i].fill(name, label, ISS_ON);
    }
    PowerOnBootSP.fill(getDeviceName(), "POWER_ON_BOOT", "Power On Boot", POWER_TAB, IP_RW, ISR_NOFMANY, 60, IPS_IDLE);

    // Auto Dew Aggressiveness (Global)
    AutoDewAggNP[AUTO_DEW_AGG].fill("AUTO_DEW_AGG_VALUE", "Global (0-10)", "%.f", 0, 10, 1, 5);
    AutoDewAggNP.fill(getDeviceName(), "AUTO_DEW_AGG", "Auto Dew Agg", DEW_TAB, IP_RW, 60, IPS_IDLE);

    // Auto Dew Aggressiveness per Port
    for (int i=0; i<DEW_HEATER_COUNT; ++i)
    {
        snprintf(name, sizeof(name), "AUTO_DEW_AGG_%d", i+1);
        snprintf(label, sizeof(label), "Port %d (1-10)", i+1);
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
    serialConnection = new Connection::Serial(this);
    serialConnection->registerHandshake([&]()
    {
        return Handshake();
    });
    registerConnection(serialConnection);

    return true;
}

//-----------------------------------------------------------------------------
bool PegasusPPBADV3::updateProperties()
{
    INDI::DefaultDevice::updateProperties();

    if (isConnected())
    {
        // Setup Parameters
        setupParams();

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

        setupComplete = true;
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

        setupComplete = false;
    }

    return true;
}
