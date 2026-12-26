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
#include <cstdint>
#include <optional>
#include <string_view>
#include <type_traits>

//-----------------------------------------------------------------------------
namespace Connection
{
class Serial;
}

namespace PegasusAstro
{

//----------------------------------------------------------------------------------------------
class MessageCode
{
    public:
        MessageCode(const char *prefix);

        MessageCode(std::string prefix);

        MessageCode(const char *prefix, unsigned channel);

        MessageCode(std::string prefix, unsigned channel);

        std::string&& str() &&;

    private:
        std::string m_str;
};

//----------------------------------------------------------------------------------------------
class Decimal
{
    public:
        Decimal(float value, unsigned precision) : m_value(value), m_precision(precision) {}

        float value() const { return m_value; }

        unsigned precision() const { return m_precision; }

    private:
        float m_value = 0;
        unsigned m_precision = 0;
};

//----------------------------------------------------------------------------------------------
class Message
{
    public:
        static constexpr unsigned capacity()
        {
            return kCapacity;
        }

        Message();

        template <typename... Args>
        Message(MessageCode code, Args &&...args);

        const std::string & code() const;

        void setCode(std::string code);

        bool ok() const;

        int status() const;

        unsigned size() const;

        const char *c_str() const;

        char *data();

        void setSize(int n);

        void clear();

        void fail(int ttyErrorCode);

        Message& operator<<(bool flag);

        Message& operator<<(char c);

        template <typename T, std::enable_if_t<std::is_integral_v<T>, bool> = 0>
        Message& operator<<(T number);

        Message& operator<<(Decimal number);

        Message& operator<<(std::string_view sv);

        bool operator==(const char *str) const;

        bool operator!=(const char *str) const;

        bool operator==(const Message &rhs) const;

        bool operator!=(const Message &rhs) const;

    private:
        // Device line limit is 79 characters.
        static constexpr unsigned kCapacity = 79;
        static constexpr unsigned kBufferSize = kCapacity + sizeof('\r') + sizeof('\n') + sizeof('\0');
        static constexpr char kDelimiter = ':';

        std::array<char, kBufferSize> m_buffer = {0};
        int m_size = 0;
        std::string m_code;
};

//----------------------------------------------------------------------------------------------
class Parser
{
    public:
        // The message must outlive the parser and returned views.
        explicit Parser(const Message &response);

        // TODO: Extraction operators

        bool nextFlag();

        std::int32_t nextInteger();

        float nextFloat();

        std::string_view nextText();

        void skip();

        bool ok() const;

        const std::string& commandCode() const;

        const char * response() const;

        const char * error() const;

    private:
        static constexpr char kDelimiter = ':';

        void fail(const char* error);

        std::string_view m_text;
        const Message* m_response = nullptr;
        const char *m_error = nullptr;
        bool m_done = false;
};


//----------------------------------------------------------------------------------------------
class Tty
{
    public:
        Tty(const char *deviceName, int portFD);

        void clear();

        Message request(const Message &command);

        int send(const Message &command);

    private:
        int writeCommand(const Message &command);
        int readResponse(Message &response);
        void logFailure(int ttyErrorCode, bool wasReading);
        const char *getDeviceName();

        static constexpr int kTimeout = 3;
        const char *m_deviceName{nullptr};
        int m_fd{0};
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
        static constexpr const int ADJUSTER_COUNT = 1;
        static constexpr const int USB_COUNT = 6;
        static constexpr const int POWER_REPORT_SIZE = 1 + POWER_PORT_COUNT + DEW_HEATER_COUNT + ADJUSTER_COUNT;

        // Device Communications
        bool handshake();
        bool sendCommand(const Message &command);
        Message sendRequest(const Message &command);
        bool checkResponse(const Parser &fields);

        // Updates
        bool updateFirmwareVersion();
        bool updatePowerStatus();
        bool updateAdjusterStatus();
        bool updatePowerConsumption();
        bool updateStepperStatus();
        bool updateUsbStatus();
        bool updatePowerReadings();
        bool updateEnvironmentReadings();

        template <typename P>
        static bool updateSwitch(P prop, bool state, unsigned index = 0, IPState status = IPS_OK);

        template <typename P, typename Range>
        static bool updateSwitches(P &prop, const Range &states, IPState status = IPS_OK);

        template <typename P, typename T>
        static bool updateNumber(P &prop, T value, unsigned index = 0, IPState status = IPS_OK);

        template <typename P, typename Range>
        static bool updateNumbers(P &prop, const Range &values, IPState status = IPS_OK);

        template <typename P, typename T>
        static bool updateText(P &prop, T &&text, unsigned index = 0, IPState status = IPS_OK);

        template <typename P, typename Range>
        static bool updateTexts(P &prop, const Range &texts, IPState status = IPS_OK);

        // Device Control
        bool reboot();

        // Power
        bool setPowerEnabled(unsigned channel, bool on);
        bool setPowerLEDEnabled(bool enabled);
        bool setPowerOnBoot(ISState * states, int n);
        bool getPowerOnBoot();
        bool doCyclePower();

        // Adjustable Output
        bool setAdjustableVoltage(unsigned channel, unsigned voltage);
        bool setAdjustableEnabled(unsigned channel, bool enabled);

        // Dew
        bool setAutoDewEnabled(unsigned channel, bool enabled);
        bool setGlobalAutoDewAgg(unsigned value);
        bool setAutoDewAgg(double values[], unsigned n);
        bool setDewDutyCycle(unsigned channel, unsigned percent);

        // USB
        bool setUsbEnabled(unsigned channel, bool enabled);

        // Focuser
        bool setFocuserMaxSpeed(unsigned maxSpeed);
        bool setFocuserMicrostepping(unsigned value);
        bool setFocuserCurrentLimit(unsigned value);
        bool setFocuserHoldTorque(bool enabled);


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
            CONSUMPTION_FIELD_COUNT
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

        struct PowerStatus
        {
            std::array<bool, POWER_PORT_COUNT> portOn = {0};
            std::array<bool, ADJUSTER_COUNT> adjustableOn = {0};
            std::array<unsigned, DEW_HEATER_COUNT> dewLevel = {0};

            static std::optional<PowerStatus> parse(Parser &fields);
        };

        struct AdjusterStatus
        {
            std::array<unsigned, ADJUSTER_COUNT> voltage;
            std::array<bool, ADJUSTER_COUNT> on;

            static std::optional<AdjusterStatus> parse(Parser& fields);
        };

        struct PowerConsumption
        {
            std::array<float, CONSUMPTION_FIELD_COUNT> stats;
            std::string uptime = 0;
        };

        struct StepperStatus
        {
            std::uint32_t position = 0;
            bool isRunning = false;
            bool isReversed = false;
        };

        struct EnvironmentReadings
        {
            float temperature = 0;
            float humidity = 0;
            float dewpoint = 0;
            bool sensorOk = false;
        };

        Message m_lastPowerStatusResponse;
        Message m_lastAdjusterStatusResponse;
        Message m_lastPowerConsumptionResponse;
        Message m_lastStepperStatusResponse;
        Message m_lastUsbStatusResponse;
        Message m_lastPowerReadingsResponse;
        Message m_lastEnvironmentalReadingsResponse;
        std::optional<Tty> m_tty;
        Connection::Serial *m_serialConnection = nullptr;
        bool m_setupComplete = false;

        static constexpr const char *ENVIRONMENT_TAB {"Environment"};
        static constexpr const char *POWER_TAB {"Power"};
        static constexpr const char *DEW_TAB {"Dew"};
        static constexpr const char *FIRMWARE_TAB {"Firmware"};
};

} // namespace PegasusAstro