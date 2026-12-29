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
void PPBADV3::System::init(Context &ctx)
{
    m_firmware[kVersion].fill("VERSION", "Version", "NA");
    m_firmware[kUptime].fill("UPTIME", "Uptime (s)", "NA");
    m_firmware.fill(ctx.deviceName(), "FIRMWARE_INFO", FIRMWARE_TAB, FIRMWARE_TAB, IP_RO, 60, IPS_IDLE);

    m_reboot[0].fill("REBOOT", "Reboot Device", ISS_OFF);
    m_reboot.fill(ctx.deviceName(), "REBOOT_DEVICE", "Device", MAIN_CONTROL_TAB, IP_RW, ISR_ATMOST1, 60, IPS_IDLE);

    m_consumption[kAvgAmps  ].fill("CONSUMPTION_AVG_AMPS",   "Avg. Amps",  "%4.2f", 0, 999, 100, 0);
    m_consumption[kAmpHours ].fill("CONSUMPTION_AMP_HOURS",  "Amp Hours",  "%4.2f", 0, 999, 100, 0);
    m_consumption[kWattHours].fill("CONSUMPTION_WATT_HOURS", "Watt Hours", "%4.2f", 0, 999, 100, 0);
    m_consumption.fill(ctx.deviceName(), "POWER_CONSUMPTION", "Consumption", MAIN_CONTROL_TAB, IP_RO, 60, IPS_IDLE);
}

void PPBADV3::System::updateProperties(Context &ctx, bool connected)
{
    if (connected)
    {
        ctx.defineProperty(m_firmware);
        ctx.defineProperty(m_consumption);
        ctx.defineProperty(m_reboot);

        updateFirmwareVersion(ctx);
    }
    else
    {
        ctx.deleteProperty(m_firmware);
        ctx.deleteProperty(m_consumption);
        ctx.deleteProperty(m_reboot);
    }
}

bool PPBADV3::System::onSwitch(SwitchEvent &event)
{
    if (!m_reboot.isNameMatch(event.propertyName))
        return false;

    auto getDeviceName = [&event]() { return event.deviceName; };
    LOG_INFO("Rebooting device...");

    bool ok = event.context.device().send("PF");
    m_reboot.setState(ok ? IPS_OK : IPS_ALERT);
    m_reboot.apply();
    return true;
}

void PPBADV3::System::onTick(Context &ctx)
{
    updateConsumption(ctx);
}

void PPBADV3::System::updateFirmwareVersion(Context &ctx)
{
    // Response: PV:<version>
    struct Firmware
    {
        std::string version;
        constexpr const char* opcode() { return "PV"; }
        void parse(Parser &in) { in >> version; }
    };

    Firmware info;
    if (auto outcome = ctx.device().query(info); outcome.has_value())
        return;

    auto getDeviceName = [&ctx]() { return ctx.deviceName(); };
    LOGF_INFO("Detected firmware %s", info.version.c_str());

    m_firmware[kVersion].setText(info.version);
    m_firmware.apply();
}

void PPBADV3::System::updateConsumption(Context &ctx)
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
    if (auto outcome = ctx.device().poll(info); outcome.has_value())
        return;

    updateNumbers(m_consumption, info.stats);
    updateText(m_firmware, info.uptime, kUptime);
}

//------------------------------------------------------------------------------
PPBADV3::Power::Power(DefaultDevice *defaultDevice, Device *device)
    : INDI::PowerInterface(defaultDevice),
      m_device(device)
{}

bool PPBADV3::Power::SetPowerPort(size_t port, bool enabled)
{
    return setPowerEnabled(port, enabled);
}

bool PPBADV3::Power::SetDewPort(size_t port, bool enabled, double dutyCycle)
{
    int percent = static_cast<int>(dutyCycle);
    return m_device->control({"D", port}, enabled ? percent : 0u);
}

bool PPBADV3::Power::SetVariablePort(size_t port, bool enabled, double voltage)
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

bool PPBADV3::Power::SetLEDEnabled(bool enabled)
{
    return m_device->control("PL", enabled);
}

bool PPBADV3::Power::SetAutoDewEnabled(size_t port, bool enabled)
{
    // Per-port autodew: ADW1:<0|1>, ADW2:<0|1>
    return m_device->control({"ADW", port}, enabled);
}

bool PPBADV3::Power::CyclePower()
{
    LOG_INFO("Cycling power ports...");
    bool ok = doCyclePower();

    if (ok)
        LOG_INFO("Cycling completed");
    else
        LOG_WARN("Errors occurred during port power cycling. Please try again.");

    return ok;
}

bool PPBADV3::Power::SetUSBPort(size_t port, bool enabled)
{
    return m_device->control({"U", port}, enabled);
}

void PPBADV3::Power::init(Context &ctx)
{
    initPowerInterface();
    initPowerOnBoot(ctx);
}

void PPBADV3::Power::updateProperties(Context &ctx, bool connected)
{
    if (connected)
        ctx.defineProperty(m_powerOnBoot);
    else
        ctx.deleteProperty(m_powerOnBoot);

    PI::updateProperties();
}

void PPBADV3::Power::save(FILE *fp)
{
    m_powerOnBoot.save(fp);
    PI::saveConfigItems(fp);
}

bool PPBADV3::Power::onSwitch(SwitchEvent &event)
{
    if (processPowerOnBootSwitch(event))
        return true;
    return PI::processSwitch(event.deviceName, event.propertyName, event.states, event.names, event.count);
}

bool PPBADV3::Power::onNumber(NumberEvent &event)
{
    return PI::processNumber(event.deviceName, event.propertyName, event.values, event.names, event.count);
}

bool PPBADV3::Power::onText(TextEvent &event)
{
    return PI::processText(event.deviceName, event.propertyName, event.texts, event.names, event.count);
}

bool PPBADV3::Power::onTick(Context &)
{
    if (!updatePowerPortStatus())
        return false;

    updateAdjusterStatus();
    updatePowerReadings();
    updateUsbStatus();
    return true;
}

void PPBADV3::Power::initPowerInterface()
{
    // Power Interface
    // TODO: Use port counts to determine capability flags
    PI::SetCapability(POWER_HAS_DC_OUT | POWER_HAS_DEW_OUT | POWER_HAS_VARIABLE_OUT |
                      POWER_HAS_VOLTAGE_SENSOR | POWER_HAS_OVERALL_CURRENT |
                      POWER_HAS_LED_TOGGLE | POWER_HAS_AUTO_DEW | POWER_HAS_POWER_CYCLE | POWER_HAS_USB_TOGGLE);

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
}

void PPBADV3::Power::initPowerOnBoot(Context &ctx)
{
    // TODO: Initialize states with PS command result
    int pobChannel = 0;
    for (int i = 1; i <= POWER_PORT_COUNT; ++i)
    {
        std::string port = std::to_string(i);
        m_powerOnBoot[pobChannel++].fill("POWER_PORT_" + port, "Power Port " + port, ISS_ON);
    }
    for (int i = 1; i <= ADJUSTER_COUNT; ++i)
    {
        m_powerOnBoot[pobChannel].fill("POWER_PORT_" + std::to_string(pobChannel + 1),
                                       "Adjustable Voltage Port " + std::to_string(i), ISS_ON);
        ++pobChannel;
    }
    m_powerOnBoot.fill(ctx.deviceName(), "POWER_ON_BOOT", "Power On Boot", POWER_TAB, IP_RW, ISR_NOFMANY, 60, IPS_IDLE);
}

bool PPBADV3::Power::processPowerOnBootSwitch(SwitchEvent &event)
{
    // TODO: Read states upon connection

    if (!m_powerOnBoot.isNameMatch(event.propertyName))
        return false;

    // PS command takes a decimal digit bit mask: 1<P1><P2><P3><P4><Boost>
    std::string mask("1");
    for (int channel = 0; channel < event.count; ++channel)
        mask += (event.states[channel] ? '1' : '0');

    bool ok = event.context.device().control("PS", mask);

    m_powerOnBoot.update(event.states, event.names, event.count);
    m_powerOnBoot.setState(ok ? IPS_OK : IPS_ALERT);
    m_powerOnBoot.apply();

    event.context.saveConfig(m_powerOnBoot);
    return true;
}

bool PPBADV3::Power::setPowerEnabled(unsigned int channel, bool on)
{
    return m_device->control({"P", channel}, on ? 100u : 0u);
}

bool PPBADV3::Power::setAdjustableVoltage(unsigned int channel, unsigned int voltage)
{
    if (channel != 0u || voltage <= 1u)
        return false;
    return m_device->control("PJ", voltage);
}

bool PPBADV3::Power::setAdjustableEnabled(unsigned channel, bool enabled)
{
    if (channel != 0u)
        return false;
    return m_device->control("PJ", enabled);
}

bool PPBADV3::Power::doCyclePower()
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

bool PPBADV3::Power::updatePowerPortStatus()
{
    PowerStatus info;
    if (auto outcome = m_device->poll(info); outcome.has_value())
        return *outcome;

    updateSwitches(PowerChannelsSP, info.portOn);
    updateSwitches(VariableChannelsSP, info.adjustableOn);
    updateNumbers(DewChannelDutyCycleNP, info.dewLevel);
    return true;
}

void PPBADV3::Power::updateAdjusterStatus()
{
    AdjusterStatus info;
    if (auto outcome = m_device->poll(info); outcome.has_value())
        return;

    updateNumbers(VariableChannelVoltsNP, info.voltage);
}

void PPBADV3::Power::updatePowerReadings()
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
    if (auto outcome = m_device->poll(info); outcome.has_value())
        return;

    updateNumbers(PowerSensorsNP, info.values);
}

void PPBADV3::Power::updateUsbStatus()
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

    UsbStatus info;
    if (auto outcome = m_device->poll(info); outcome.has_value())
        return;

    updateSwitches(PI::USBPortSP, info.on);
    return;
}

//------------------------------------------------------------------------------
void PPBADV3::AutoDewSettings::init(Context &ctx)
{
    // Global
    globalAggressivenenss[0].fill("AUTO_DEW_AGG_VALUE", "Global (0-10)", "%.f", 0, 10, 1, 5);
    globalAggressivenenss.fill(ctx.deviceName(), "AUTO_DEW_AGG", "Auto Dew Agg", "Dew", IP_RW, 60, IPS_IDLE);

    // Per port
    for (int i = 0; i < DEW_HEATER_COUNT; ++i)
    {
        std::string port = std::to_string(i + 1);
        perPortAggressiveness[i].fill("AUTO_DEW_AGG_" + port, "Port " + port + " (1-10)", "%.f", 1, 10, 1, 5);
    }
    // TODO (TODEW!) : Use tab name constant
    perPortAggressiveness.fill(ctx.deviceName(), "AUTO_DEW_AGG_PER_PORT", "Per-Port Agg", "Dew", IP_RW, 60, IPS_IDLE);
}

void PPBADV3::AutoDewSettings::updateProperties(Context &ctx, bool connected)
{
    if (connected)
    {
        ctx.defineProperty(globalAggressivenenss);
        ctx.defineProperty(perPortAggressiveness);
    }
    else
    {
        ctx.deleteProperty(globalAggressivenenss);
        ctx.deleteProperty(perPortAggressiveness);
    }
}

void PPBADV3::AutoDewSettings::save(FILE *fp)
{
    globalAggressivenenss.save(fp);
    perPortAggressiveness.save(fp);
}

bool PPBADV3::AutoDewSettings::onNumber(NumberEvent &event)
{
    // Auto Dew Aggressiveness (Global)
    if (globalAggressivenenss.isNameMatch(event.propertyName))
    {
        unsigned aggressiveness = event.values[0];
        if (event.context.device().control("DA", aggressiveness))
        {
            globalAggressivenenss[0].setValue(aggressiveness);
            globalAggressivenenss.setState(IPS_OK);
        }
        else
        {
            globalAggressivenenss.setState(IPS_ALERT);
        }
        globalAggressivenenss.apply();
        // TODO: Save config?
        return true;
    }

    // Auto Dew Aggressiveness per Port
    if (perPortAggressiveness.isNameMatch(event.propertyName))
    {
        if (event.count < DEW_HEATER_COUNT)
            return true;

        bool ok = true;
        for (unsigned channel = 0; channel < DEW_HEATER_COUNT; ++channel)
        {
            unsigned aggressiveness = event.values[channel];
            event.values[channel] = aggressiveness;
            ok = event.context.device().control({"DA", channel}, aggressiveness) &&ok;
        }

        if (ok)
            perPortAggressiveness.update(event.values, event.names, event.count);

        perPortAggressiveness.setState(ok ? IPS_OK : IPS_ALERT);
        perPortAggressiveness.apply();
        event.context.saveConfig(globalAggressivenenss);
        return true;
    }

    return false;
}

//------------------------------------------------------------------------------
void PPBADV3::FocuserSettingsProp::init(Context &ctx)
{
    prop[kMaxSpeed].fill("SETTING_MAX_SPEED", "Max Speed", "%.f", 0, 1000, 100, 200);
    prop[kMicrosteps].fill("SETTING_MICROSTEPPING", "Microstepping", "%.f", 1, 32, 1, 2);
    prop[kCurrentLimit].fill("SETTING_CURRENT_LIMIT", "Current Limit (mA)", "%.f", 0, 3000, 100, 1000);
    prop[kHoldTorque].fill("SETTING_HOLD_TORQUE", "Hold Torque (0/1)", "%.f", 0, 1, 1, 0);
    prop.fill(ctx.deviceName(), "FOCUSER_SETTINGS", "Settings", FOCUS_TAB, IP_RW, 60, IPS_IDLE);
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

//==============================================================================
// PPBADV3
//==============================================================================

//------------------------------------------------------------------------------
PPBADV3::PPBADV3() : INDI::DefaultDevice(),
    INDI::FocuserInterface(this),
    INDI::WeatherInterface(this),
    m_power(this, &m_device)
{
    setVersion(driverVersionMajor, driverVersionMinor);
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
    m_device.setDeviceName(getDeviceName());
    m_device.connect(&m_tty.value());

    Message response = m_device.request("P#");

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
/// Updates
//////////////////////////////////////////////////////////////////////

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
    if (auto outcome = m_device.poll(stepper); outcome.has_value())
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
    if (auto outcome = m_device.poll(environment); outcome.has_value())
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



//////////////////////////////////////////////////////////////////////
/// FocuserInterface Implementation
//////////////////////////////////////////////////////////////////////

//------------------------------------------------------------------------------
IPState PPBADV3::MoveAbsFocuser(uint32_t targetTicks)
{
    return m_device.control("SM", targetTicks) ? IPS_BUSY : IPS_ALERT;
}

//------------------------------------------------------------------------------
IPState PPBADV3::MoveRelFocuser(FocusDirection dir, uint32_t ticks)
{
    // The device does not echo a leading positive sign in its response.
    int32_t signedTicks = (dir == FOCUS_INWARD) ? -int32_t(ticks) : int32_t(ticks);
    return m_device.control("SG", signedTicks) ? IPS_BUSY : IPS_ALERT;
}

//------------------------------------------------------------------------------
bool PPBADV3::AbortFocuser()
{
    Message response = m_device.request({"SH"});
    return response == "SH:1";
}

//------------------------------------------------------------------------------
bool PPBADV3::ReverseFocuser(bool enabled)
{
    return m_device.control("SR", enabled);
}

//------------------------------------------------------------------------------
bool PPBADV3::SyncFocuser(uint32_t ticks)
{
    return m_device.control("SC", ticks);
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
        SwitchEvent event{{this}, getDeviceName(), name, states, names, n};

        if (m_system.onSwitch(event))
            return true;

        if (m_power.onSwitch(event))
            return true;

        // Focuser Interface
        if (FI::processSwitch(dev, name, states, names, n))
            return true;
    }

    return DefaultDevice::ISNewSwitch(dev, name, states, names, n);
}

//------------------------------------------------------------------------------
bool PPBADV3::ISNewNumber(const char * dev, const char * name, double values[], char * names[], int n)
{
    if (dev && std::string_view(dev) == getDeviceName())
    {
        NumberEvent event{this, getDeviceName(), name, values, names, n};

        if (m_power.onNumber(event))
            return true;

        if (m_autoDewSettings.onNumber(event))
            return true;

        // Focuser Settings
        if (m_focuserSettings.onNumber(name, values, names, n, m_device))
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
    }

    return INDI::DefaultDevice::ISNewNumber(dev, name, values, names, n);
}

//------------------------------------------------------------------------------
bool PPBADV3::ISNewText(const char * dev, const char * name, char * texts[], char * names[], int n)
{
    if (dev && std::string_view(dev) == getDeviceName())
    {
        // USB/Power labels
        TextEvent event{this, getDeviceName(), name, texts, names, n};
        if (m_power.onText(event))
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

    m_power.save(fp);
    m_autoDewSettings.save(fp);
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

    Context context(this);
    if (m_power.onTick(context))
    {
        m_system.onTick(context);
        updateStepperStatus();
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

    addAuxControls();

    Context context(this);
    m_system.init(context);
    m_power.init(context);
    m_autoDewSettings.init(context);
    m_focuserSettings.init(context);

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
bool PPBADV3::updateProperties()
{
    INDI::DefaultDevice::updateProperties();

    Context context(this);
    bool connected = isConnected();

    m_system.updateProperties(context, connected);
    m_power.updateProperties(context, connected);
    m_autoDewSettings.updateProperties(context, connected);

    if (isConnected())
    {
        // Focuser
        FI::updateProperties();
        defineProperty(m_focuserSettings.prop);

        // Weather
        WI::updateProperties();

        m_setupComplete = true;
    }
    else
    {
        // Focuser
        FI::updateProperties();
        deleteProperty(m_focuserSettings.prop);

        // Weather
        WI::updateProperties();

        m_setupComplete = false;
    }

    return true;
}

} // namespace PegasusAstro
