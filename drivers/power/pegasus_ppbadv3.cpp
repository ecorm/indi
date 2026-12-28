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
#include "connectionplugins/connectionserial.h"

#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <utility>

#include <termios.h>
#include <sys/ioctl.h>

namespace PegasusAstro
{

namespace
{

//==============================================================================
// Global driver singleton
//==============================================================================
std::unique_ptr<PegasusAstro::PPBADV3> ppbadv3(new PegasusAstro::PPBADV3());


//==============================================================================
// Constants
//==============================================================================
inline constexpr const char *ENVIRONMENT_TAB {"Environment"};
inline constexpr const char *FIRMWARE_TAB {"Firmware"};


//==============================================================================
// Property Update Helpers
//==============================================================================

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
bool updateText(P &prop, T &&text, unsigned index = 0, IPState status = IPS_OK)
{
    bool changed = false;
    if (prop[index].getText() != text)
    {
        prop[index].setText(std::forward<T>(text));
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
// Query Structs
//==============================================================================

//------------------------------------------------------------------------------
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

//------------------------------------------------------------------------------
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


//==============================================================================
// Property Wrappers
//==============================================================================

//------------------------------------------------------------------------------
void PPBADV3::RebootProp::init(const char *deviceName)
{
    prop[0].fill("REBOOT", "Reboot Device", ISS_OFF);
    prop.fill(deviceName, "REBOOT_DEVICE", "Device", MAIN_CONTROL_TAB, IP_RW, ISR_ATMOST1, 60, IPS_IDLE);
}

bool PPBADV3::RebootProp::onSwitch(const char *name, Device &device)
{
    if (!prop.isNameMatch(name))
        return false;

    bool ok = device.send("PF");
    prop.setState(ok ? IPS_OK : IPS_ALERT);
    prop.apply();
    return true;
}

//------------------------------------------------------------------------------
void PPBADV3::ConsumptionProp::init(const char *deviceName)
{
    prop[kAvgAmps  ].fill("CONSUMPTION_AVG_AMPS",   "Avg. Amps",  "%4.2f", 0, 999, 100, 0);
    prop[kAmpHours ].fill("CONSUMPTION_AMP_HOURS",  "Amp Hours",  "%4.2f", 0, 999, 100, 0);
    prop[kWattHours].fill("CONSUMPTION_WATT_HOURS", "Watt Hours", "%4.2f", 0, 999, 100, 0);
    prop.fill(deviceName, "POWER_CONSUMPTION", "Consumption", MAIN_CONTROL_TAB, IP_RO, 60, IPS_IDLE);
}

void PPBADV3::ConsumptionProp::update(std::array<float, kItemCount> stats)
{
    updateNumbers(prop, stats);
}

//------------------------------------------------------------------------------
void PPBADV3::PowerOnBootProp::init(const char *deviceName, const char *tab)
{
    // TODO: Initialize states with PS command result
    int pobChannel = 0;
    for (int i = 1; i <= POWER_PORT_COUNT; ++i)
    {
        std::string port = std::to_string(i);
        prop[pobChannel++].fill("POWER_PORT_" + port, "Power Port " + port, ISS_ON);
    }
    for (int i = 1; i <= ADJUSTER_COUNT; ++i)
    {
        prop[pobChannel].fill("POWER_PORT_" + std::to_string(pobChannel + 1),
                              "Adjustable Voltage Port " + std::to_string(i), ISS_ON);
        ++pobChannel;
    }
    prop.fill(deviceName, "POWER_ON_BOOT", "Power On Boot", tab, IP_RW, ISR_NOFMANY, 60, IPS_IDLE);
}

bool PPBADV3::PowerOnBootProp::onSwitch(const char *name, ISState *states, char *names[], int n, Device &device)
{
    // TODO: Read states upon connection

    if (!prop.isNameMatch(name))
        return false;

    // PS command takes a decimal digit bit mask: 1<P1><P2><P3><P4><Boost>
    std::string mask("1");
    for (int channel = 0; channel < n; ++channel)
        mask += (states[channel] ? '1' : '0');

    bool ok = device.control("PS", mask);

    prop.update(states, names, n);
    prop.setState(ok ? IPS_OK : IPS_ALERT);
    prop.apply();
    return true;
}

void PPBADV3::PowerOnBootProp::save(FILE *fp) { prop.save(fp); }

//------------------------------------------------------------------------------
void PPBADV3::AutoDewAggressivenessProp::init(const char *deviceName, const char *tab)
{
    // Global
    global[0].fill("AUTO_DEW_AGG_VALUE", "Global (0-10)", "%.f", 0, 10, 1, 5);
    global.fill(deviceName, "AUTO_DEW_AGG", "Auto Dew Agg", "Dew", IP_RW, 60, IPS_IDLE);

    // Per port
    for (int i = 0; i < DEW_HEATER_COUNT; ++i)
    {
        std::string port = std::to_string(i + 1);
        perPort[i].fill("AUTO_DEW_AGG_" + port, "Port " + port + " (1-10)", "%.f", 1, 10, 1, 5);
    }
    perPort.fill(deviceName, "AUTO_DEW_AGG_PER_PORT", "Per-Port Agg", tab, IP_RW, 60, IPS_IDLE);
}

//------------------------------------------------------------------------------
bool PPBADV3::AutoDewAggressivenessProp::onNumber(const char *name, double values[], char *names[], int n, Device &device)
{
    // Auto Dew Aggressiveness (Global)
    if (global.isNameMatch(name))
    {
        if (device.control("DA", static_cast<unsigned>(values[0])))
        {
            global[0].setValue(values[0]);
            global.setState(IPS_OK);
        }
        else
        {
            global.setState(IPS_ALERT);
        }
        global.apply();
        // TODO: Save config?
        return true;
    }

    // Auto Dew Aggressiveness per Port
    if (perPort.isNameMatch(name))
    {
        if (n < DEW_HEATER_COUNT)
            return false;

        bool ok = true;
        for (unsigned channel = 0; channel < DEW_HEATER_COUNT; ++channel)
            ok = device.control({"DA", channel}, static_cast<unsigned>(values[channel])) &&ok;

        if (ok)
            perPort.update(values, names, n);
        perPort.setState(ok ? IPS_OK : IPS_ALERT);
        perPort.apply();
        return true;
    }

    return false;
}

void PPBADV3::AutoDewAggressivenessProp::save(FILE *fp)
{
    global.save(fp);
    perPort.save(fp);
}

//------------------------------------------------------------------------------
void PPBADV3::FocuserSettingsProp::init(const char *deviceName)
{
    prop[kMaxSpeed].fill("SETTING_MAX_SPEED", "Max Speed", "%.f", 0, 1000, 100, 200);
    prop[kMicrosteps].fill("SETTING_MICROSTEPPING", "Microstepping", "%.f", 1, 32, 1, 2);
    prop[kCurrentLimit].fill("SETTING_CURRENT_LIMIT", "Current Limit (mA)", "%.f", 0, 3000, 100, 1000);
    prop[kHoldTorque].fill("SETTING_HOLD_TORQUE", "Hold Torque (0/1)", "%.f", 0, 1, 1, 0);
    prop.fill(deviceName, "FOCUSER_SETTINGS", "Settings", FOCUS_TAB, IP_RW, 60, IPS_IDLE);
}

bool PPBADV3::FocuserSettingsProp::onNumber(const char *name, double values[], char *names[], int n, Device &device)
{
    if (!prop.isNameMatch(name))
        return false;

    prop.update(values, names, n);

    device.control("SS",    static_cast<unsigned>(prop[kMaxSpeed    ].getValue()));
    device.control("MSTEP", static_cast<unsigned>(prop[kMicrosteps  ].getValue()));
    device.control("MCUR",  static_cast<unsigned>(prop[kCurrentLimit].getValue()));
    device.control("MHLD",  static_cast<bool    >(prop[kHoldTorque  ].getValue()));

    prop.setState(IPS_OK);
    prop.apply();
    return true;
}

void PPBADV3::FocuserSettingsProp::save(FILE *fp) { prop.save(fp); }

//------------------------------------------------------------------------------
void PPBADV3::FirmwareProp::init(const char *deviceName)
{
    prop[kVersion].fill("VERSION", "Version", "NA");
    prop[kUptime].fill("UPTIME", "Uptime (s)", "NA");
    prop.fill(deviceName, "FIRMWARE_INFO", FIRMWARE_TAB, FIRMWARE_TAB, IP_RO, 60, IPS_IDLE);
}

void PPBADV3::FirmwareProp::setVersion(const std::string &version)
{
    prop[kVersion].setText(version);
    prop.apply();
}

void PPBADV3::FirmwareProp::updateUptime(const std::string &uptime)
{
    updateText(prop, uptime, kUptime);
}

//==============================================================================
// PPBADV3
//==============================================================================

//------------------------------------------------------------------------------
PPBADV3::PPBADV3() : INDI::DefaultDevice(),
    INDI::FocuserInterface(this),
    INDI::WeatherInterface(this),
    INDI::PowerInterface(this)
{
    setVersion(1, 0);
}

//------------------------------------------------------------------------------
const char * PPBADV3::getDefaultName()
{
    return "Pegasus PPBADV3";
}

//------------------------------------------------------------------------------
bool PPBADV3::handshake()
{
    m_tty.emplace(m_serialConnection->getPortFD());
    m_device->connect(&m_tty.value());

    Message response = m_device->request("P#");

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

//------------------------------------------------------------------------------
bool PPBADV3::setPowerEnabled(unsigned channel, bool on)
{
    return m_device->control({"P", channel}, on ? 100u : 0u);
}

//------------------------------------------------------------------------------
bool PPBADV3::setAdjustableVoltage(unsigned channel, unsigned voltage)
{
    if (channel != 0u || voltage <= 1u)
        return false;
    return m_device->control("PJ", voltage);
}

//------------------------------------------------------------------------------
bool PPBADV3::setAdjustableEnabled(unsigned channel, bool enabled)
{
    if (channel != 0u)
        return false;
    return m_device->control("PJ", enabled);
}

//------------------------------------------------------------------------------
bool PPBADV3::getPowerOnBoot()
{
    // TODO
    // Device stores power states, we'll read them during getSensorData
    return true;
}

//------------------------------------------------------------------------------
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

//------------------------------------------------------------------------------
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
    m_firmware.setVersion(firmware.version);
    return true;
}

//------------------------------------------------------------------------------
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

//------------------------------------------------------------------------------
bool PPBADV3::updateAdjusterStatus()
{
    AdjusterStatus adjuster;
    if (auto outcome = m_device->poll(adjuster); outcome.has_value())
        return *outcome;

    updateNumbers(PI::VariableChannelVoltsNP, adjuster.voltage);
    return true;
}

//------------------------------------------------------------------------------
bool PPBADV3::updatePowerConsumption()
{
    struct PowerConsumption
    {
        std::array<float, ConsumptionProp::kItemCount> stats = {0};
        std::string uptime;

        constexpr const char *opcode() { return "PC"; }

        void parse(Parser &in)
        {
            // Response: PC:<avgAmps>:<ampHours>:<wattHours>:<uptimeSeconds>
            in >> stats >> uptime;
        }
    };

    PowerConsumption consumption;
    if (auto outcome = m_device->poll(consumption); outcome.has_value())
        return *outcome;

    m_consumption.update(consumption.stats);
    m_firmware.updateUptime(consumption.uptime);
    return true;
}

//------------------------------------------------------------------------------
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

//------------------------------------------------------------------------------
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

//------------------------------------------------------------------------------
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

//------------------------------------------------------------------------------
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


//////////////////////////////////////////////////////////////////////
/// PowerInterface Implementation
//////////////////////////////////////////////////////////////////////

//------------------------------------------------------------------------------
bool PPBADV3::SetPowerPort(size_t port, bool enabled)
{
    return setPowerEnabled(port, enabled);
}

//------------------------------------------------------------------------------
bool PPBADV3::SetDewPort(size_t port, bool enabled, double dutyCycle)
{
    int percent = static_cast<int>(dutyCycle);
    return m_device->control({"D", port}, enabled ? percent : 0u);
}

//------------------------------------------------------------------------------
bool PPBADV3::SetVariablePort(size_t port, bool enabled, double voltage)
{
    // The device does not support fractional voltages.
    double truncatedVoltage = std::trunc(voltage);

    // If a fractional voltage was passed in, force an update of the VariableChannelVoltsNP
    // property so that the user sees that the actual voltage is not fractional.
    if (voltage != truncatedVoltage)
        m_device->forget("AJ");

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

//------------------------------------------------------------------------------
bool PPBADV3::SetLEDEnabled(bool enabled)
{
    return m_device->control("PL", enabled);
}

//------------------------------------------------------------------------------
bool PPBADV3::SetAutoDewEnabled(size_t port, bool enabled)
{
    // Per-port autodew: ADW1:<0|1>, ADW2:<0|1>
    return m_device->control({"ADW", port}, enabled);
}

//------------------------------------------------------------------------------
bool PPBADV3::CyclePower()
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
bool PPBADV3::SetUSBPort(size_t port, bool enabled)
{
    return m_device->control({"U", port}, enabled);
}


//////////////////////////////////////////////////////////////////////
/// FocuserInterface Implementation
//////////////////////////////////////////////////////////////////////

//------------------------------------------------------------------------------
IPState PPBADV3::MoveAbsFocuser(uint32_t targetTicks)
{
    return m_device->control("SM", targetTicks) ? IPS_BUSY : IPS_ALERT;
}

//------------------------------------------------------------------------------
IPState PPBADV3::MoveRelFocuser(FocusDirection dir, uint32_t ticks)
{
    // The device does not echo a leading positive sign in its response.
    int32_t signedTicks = (dir == FOCUS_INWARD) ? -int32_t(ticks) : int32_t(ticks);
    return m_device->control("SG", signedTicks) ? IPS_BUSY : IPS_ALERT;
}

//------------------------------------------------------------------------------
bool PPBADV3::AbortFocuser()
{
    Message response = m_device->request({"SH"});
    return response == "SH:1";
}

//------------------------------------------------------------------------------
bool PPBADV3::ReverseFocuser(bool enabled)
{
    return m_device->control("SR", enabled);
}

//------------------------------------------------------------------------------
bool PPBADV3::SyncFocuser(uint32_t ticks)
{
    return m_device->control("SC", ticks);
}

//------------------------------------------------------------------------------
bool PPBADV3::SetFocuserBacklash(int32_t steps)
{
    // PPBADV3 doesn't have explicit backlash command in documentation
    // TODO: Handle this in software
    INDI_UNUSED(steps);
    LOG_WARN("Focuser backlash is not supported");
    return true;
}

//------------------------------------------------------------------------------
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

//------------------------------------------------------------------------------
bool PPBADV3::ISNewSwitch(const char * dev, const char * name, ISState * states, char * names[], int n)
{
    if (dev && std::string_view(dev) == getDeviceName())
    {
        // Reboot
        if (m_reboot.onSwitch(name, *m_device))
        {
            LOG_INFO("Rebooting device...");
            return true;
        }

        // Power on boot
        if (m_powerOnBoot.onSwitch(name, states, names, n, *m_device))
        {
            saveConfig(m_powerOnBoot.prop);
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

//------------------------------------------------------------------------------
bool PPBADV3::ISNewNumber(const char * dev, const char * name, double values[], char * names[], int n)
{
    if (dev && std::string_view(dev) == getDeviceName())
    {
        // Auto Dew Aggressiveness
        if (m_autoDewAggressiveness.onNumber(name, values, names, n, m_device.value()))
        {
            saveConfig(m_autoDewAggressiveness.global);
            return true;
        }

        // Focuser Settings
        if (m_focuserSettings.onNumber(name, values, names, n, m_device.value()))
        {
            saveConfig(m_focuserSettings.prop);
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

//------------------------------------------------------------------------------
bool PPBADV3::ISNewText(const char * dev, const char * name, char * texts[], char * names[], int n)
{
    if (dev && std::string_view(dev) == getDeviceName())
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

//------------------------------------------------------------------------------
bool PPBADV3::saveConfigItems(FILE * fp)
{
    INDI::DefaultDevice::saveConfigItems(fp);
    FI::saveConfigItems(fp);
    WI::saveConfigItems(fp);
    PI::saveConfigItems(fp);

    m_powerOnBoot.save(fp);
    m_autoDewAggressiveness.save(fp);
    m_focuserSettings.save(fp);

    return true;
}


//////////////////////////////////////////////////////////////////////
/// Timer
//////////////////////////////////////////////////////////////////////

//------------------------------------------------------------------------------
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
        updateEnvironmentReadings();
    }

    SetTimer(getCurrentPollingPeriod());
}


//////////////////////////////////////////////////////////////////////
/// Properties
//////////////////////////////////////////////////////////////////////

//------------------------------------------------------------------------------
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
    PI::initProperties(PI::POWER_TAB, POWER_PORT_COUNT, DEW_HEATER_COUNT, ADJUSTER_COUNT, DEW_HEATER_COUNT, USB_COUNT);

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
        for (int i = 0; i < USB_COUNT; ++i)
            PI::USBPortLabelsTP[i].setLabel("USB Port " + std::to_string(i + 1));
    }

    addAuxControls();

    const char* deviceName = getDeviceName();
    m_reboot.init(deviceName);
    m_consumption.init(deviceName);
    m_powerOnBoot.init(deviceName, PI::POWER_TAB);
    m_autoDewAggressiveness.init(deviceName, PI::DEW_TAB);
    m_focuserSettings.init(deviceName);
    m_firmware.init(deviceName);

    // Serial Connection
    // TODO: Who deletes m_serialConnection?
    m_device.emplace(deviceName);
    m_serialConnection = new Connection::Serial(this);
    m_serialConnection->registerHandshake([&]()
    {
        return handshake();
    });
    registerConnection(m_serialConnection);

    return true;
}

//------------------------------------------------------------------------------
bool PPBADV3::updateProperties()
{
    INDI::DefaultDevice::updateProperties();

    if (isConnected())
    {
        // Setup Parameters
        updateFirmwareVersion();

        // Main Control
        defineProperty(m_consumption.prop);
        defineProperty(m_reboot.prop);

        // Power
        defineProperty(m_powerOnBoot.prop);

        // Dew
        defineProperty(m_autoDewAggressiveness.global);
        defineProperty(m_autoDewAggressiveness.perPort);

        // Focuser
        FI::updateProperties();
        defineProperty(m_focuserSettings.prop);

        // Weather
        WI::updateProperties();

        // Power Interface
        PI::updateProperties();

        // Firmware
        defineProperty(m_firmware.prop);

        m_setupComplete = true;
    }
    else
    {
        // Main Control
        deleteProperty(m_consumption.prop);
        deleteProperty(m_reboot.prop);

        // Power
        deleteProperty(m_powerOnBoot.prop);

        // Dew
        deleteProperty(m_autoDewAggressiveness.global);
        deleteProperty(m_autoDewAggressiveness.perPort);

        // Focuser
        FI::updateProperties();
        deleteProperty(m_focuserSettings.prop);

        // Weather
        WI::updateProperties();

        // Power Interface
        PI::updateProperties();

        // Firmware
        deleteProperty(m_firmware.prop);

        m_setupComplete = false;
    }

    return true;
}

} // namespace PegasusAstro
