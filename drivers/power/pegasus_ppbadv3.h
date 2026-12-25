/*******************************************************************************
  Copyright(c) 2026 Jasem Mutlaq. All rights reserved.

  Pegasus Power Box Advance Gen 3 Driver.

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

#pragma once

#include "defaultdevice.h"
#include "indifocuserinterface.h"
#include "indiweatherinterface.h"
#include "indipowerinterface.h"
#include <array>
#include <optional>
#include <stdint.h>

//-----------------------------------------------------------------------------
namespace Connection
{
class Serial;
}

namespace PegasusAstro
{

//----------------------------------------------------------------------------------------------
class Message
{
    public:
        static constexpr unsigned capacity()
        {
            return m_capacity;
        }

        Message();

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

        bool ok() const;

        int status() const;

        unsigned size() const;

        const char *c_str() const;

        char *data();

        void finish(int bytesRead);

        void fail(int ttyErrorCode);

        bool operator==(const char *str) const;

        bool operator!=(const char *str) const;

        bool operator==(const Message &rhs) const;

        bool operator!=(const Message &rhs) const;

    private:
        // Device line limit is 79 characters. Add an extra character in buffer for
        // newline and another for nul terminator.
        // TODO: Move framing details to SerialTty class
        static constexpr unsigned m_capacity = 79;
        std::array < char, m_capacity + 2 > m_buffer = {0};
        int m_size = 0; // Size excludes newline
};


//----------------------------------------------------------------------------------------------
class Tty
{
    public:
        explicit Tty(const char *deviceName) : m_deviceName(deviceName) {}

        virtual ~Tty() = default;

        virtual Message handshake(const Message &command) = 0;

        virtual Message request(const Message &command) = 0;

        virtual int send(const Message &command) = 0;

    protected:
        const char *getDeviceName()
        {
            return m_deviceName;
        }

        const char *m_deviceName = "unknown";
};

//----------------------------------------------------------------------------------------------
class SerialTty : public Tty
{
    public:
        SerialTty(const char *deviceName, int portFD);

        Message handshake(const Message &command) override;

        Message request(const Message &command) override;

        int send(const Message &command) override;

    private:
        using Base = Tty;

        int writeCommand(const Message &command);
        int readResponse(Message &response);
        void logSerialFailure(int ttyErrorCode, bool wasReading);

        static constexpr int kTimeout = 3;
        int m_fd{0};
        int m_sentinel{'\r'};
};

//----------------------------------------------------------------------------------------------
class SimTty : public Tty
{
    public:
        explicit SimTty(const char *deviceName);

        Message handshake(const Message &command) override;

        Message request(const Message &command) override;

        int send(const Message &command) override;

    private:
        using Base = Tty;
};

//-----------------------------------------------------------------------------
class PPBADV3 :
    public INDI::DefaultDevice,
    public INDI::FocuserInterface,
    public INDI::WeatherInterface,
    public INDI::PowerInterface
{
    public:
        PPBADV3();

        virtual bool initProperties() override;
        virtual bool updateProperties() override;

        virtual bool ISNewNumber(const char *dev, const char *name, double values[], char *names[], int n) override;
        virtual bool ISNewSwitch(const char *dev, const char *name, ISState *states, char *names[], int n) override;
        virtual bool ISNewText(const char *dev, const char *name, char *texts[], char *names[], int n) override;

    protected:
        const char *getDefaultName() override;
        virtual bool saveConfigItems(FILE *fp) override;
        virtual void simulationTriggered(bool enabled) override;

        // Event loop
        virtual void TimerHit() override;

        // Focuser Overrides
        virtual IPState MoveAbsFocuser(uint32_t targetTicks) override;
        virtual IPState MoveRelFocuser(FocusDirection dir, uint32_t ticks) override;
        virtual bool AbortFocuser() override;
        virtual bool ReverseFocuser(bool enabled) override;
        virtual bool SyncFocuser(uint32_t ticks) override;
        virtual bool SetFocuserBacklash(int32_t steps) override;
        virtual bool SetFocuserBacklashEnabled(bool enabled) override;

        // Weather Overrides
        virtual IPState updateWeather() override
        {
            return IPS_OK;
        }

        // Power Interface Overrides
        virtual bool SetPowerPort(size_t port, bool enabled) override;
        virtual bool SetDewPort(size_t port, bool enabled, double dutyCycle) override;
        virtual bool SetVariablePort(size_t port, bool enabled, double voltage) override;
        virtual bool SetLEDEnabled(bool enabled) override;
        virtual bool SetAutoDewEnabled(size_t port, bool enabled) override;
        virtual bool CyclePower() override;
        virtual bool SetUSBPort(size_t port, bool enabled) override;

    private:
        static constexpr const int POWER_PORT_COUNT = 4;
        static constexpr const int DEW_HEATER_COUNT = 2;
        static constexpr const int ADJUSTABLE_COUNT = 1;
        static constexpr const int USB_COUNT = 6;
        static constexpr const int POWER_REPORT_SIZE = 1 + POWER_PORT_COUNT + DEW_HEATER_COUNT + ADJUSTABLE_COUNT;

        struct PowerStatus
        {
            std::array<uint8_t, POWER_PORT_COUNT> powerDutyCycle = {0};
            std::array<uint8_t, DEW_HEATER_COUNT> dewDutyCycle = {0};
            std::array<uint8_t, ADJUSTABLE_COUNT> adjustableVoltage = {0};
            std::array<bool, ADJUSTABLE_COUNT> adjustableEnabled = {0};

            PowerStatus();
            PowerStatus(const std::vector<std::string> &powerReport);
        };

        // Device Communications
        bool handshake();
        bool sendCommand(const Message &command);
        Message sendRequest(const Message &command);
        std::vector<std::string> split(const std::string &input, const std::string &regex);

        // Get Data
        bool setupParams();
        bool sendFirmware();
        bool getSensorData();
        bool getPowerStatusFields(std::vector<std::string> &fields);
        bool getAdjusterData();
        bool getPowerData();
        bool getStepperData();
        bool getAutoDewData();
        bool getUSBStatus();
        bool getInputVoltageCurrentData();
        bool getEnvironmentalData();

        // Device Control
        bool reboot();

        // Power
        bool setPowerEnabled(uint8_t port, uint8_t value);
        bool setPowerLEDEnabled(bool enabled);
        bool setPowerOnBoot(ISState * states, int n);
        bool getPowerOnBoot();

        // Adjustable Output
        bool setAdjustableVoltage(uint8_t port, uint8_t voltage);
        bool setAdjustableEnabled(uint8_t port, bool enabled);

        // Dew
        bool setAutoDewEnabled(uint8_t port, bool enabled);
        bool setGlobalAutoDewAgg(uint8_t value);
        bool setAutoDewAgg(double values[], int n);
        bool setDewDutyCycle(uint8_t id, int percent);

        // USB
        bool setUSBPortEnabled(uint8_t port, bool enabled);

        // Focuser
        bool setFocuserMaxSpeed(uint16_t maxSpeed);
        bool setFocuserMicrostepping(uint8_t value);
        bool setFocuserCurrentLimit(uint16_t value);
        bool setFocuserHoldTorque(bool enabled);

        /**
         * @return Return true if stepper data different from last data.
         */
        bool stepperUpdated(const std::vector<std::string> &result, uint8_t index);

        bool setupComplete { false };

        Connection::Serial *serialConnection { nullptr };

        ////////////////////////////////////////////////////////////////////////////////////
        /// Main Control
        ////////////////////////////////////////////////////////////////////////////////////
        /// Reboot Device
        INDI::PropertySwitch RebootSP {1};

        // Power Consumption
        INDI::PropertyNumber PowerConsumptionNP {3};
        enum
        {
            CONSUMPTION_AVG_AMPS,
            CONSUMPTION_AMP_HOURS,
            CONSUMPTION_WATT_HOURS,
        };

        // Select which power is ON on bootup
        INDI::PropertySwitch PowerOnBootSP {POWER_PORT_COUNT};

        ////////////////////////////////////////////////////////////////////////////////////
        /// Dew Group
        ////////////////////////////////////////////////////////////////////////////////////
        // Auto Dew Aggressiveness (Global)
        enum
        {
            AUTO_DEW_AGG,
        };
        INDI::PropertyNumber AutoDewAggNP {1};

        // Auto Dew Aggressiveness per Port
        INDI::PropertyNumber AutoDewAggPerPortNP {DEW_HEATER_COUNT};
        enum
        {
            AUTO_DEW_AGG_1,
            AUTO_DEW_AGG_2,
        };

        ////////////////////////////////////////////////////////////////////////////////////
        /// Focuser
        ////////////////////////////////////////////////////////////////////////////////////
        // Focuser settings
        INDI::PropertyNumber FocuserSettingsNP {4};
        enum
        {
            SETTING_MAX_SPEED,
            SETTING_MICROSTEPPING,
            SETTING_CURRENT_LIMIT,
            SETTING_HOLD_TORQUE
        };

        ////////////////////////////////////////////////////////////////////////////////////
        /// Firmware
        ////////////////////////////////////////////////////////////////////////////////////
        INDI::PropertyText FirmwareTP {2};
        enum
        {
            FIRMWARE_VERSION,
            FIRMWARE_UPTIME
        };

        std::optional<SerialTty> m_serialTty;
        std::optional<SimTty> m_simTty;
        Tty *m_tty{nullptr};
        std::vector<std::string> lastSensorData, lastAdjusterData, lastPowerData,
            lastStepperData, lastAutoDewData, lastVRData, lastESData;
        PowerStatus lastPowerStatus;
        std::array<std::optional<uint8_t>, ADJUSTABLE_COUNT> lastAdjustableVolts;
        std::array<std::optional<bool>, ADJUSTABLE_COUNT> lastAdjustableEnabledState;
        bool focusMotorRunning { false };
        char stopChar { '\r' };

        static constexpr const char *ENVIRONMENT_TAB {"Environment"};
        static constexpr const char *POWER_TAB {"Power"};
        static constexpr const char *DEW_TAB {"Dew"};
        static constexpr const char *FIRMWARE_TAB {"Firmware"};
};

} // namespace PegasusAstro