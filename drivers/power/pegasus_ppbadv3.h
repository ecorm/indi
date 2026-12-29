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
#include "pegasus_comms.h"

#include <cstdint>
#include <optional>

//------------------------------------------------------------------------------
namespace Connection
{
class Serial;
}

namespace PegasusAstro
{

//------------------------------------------------------------------------------
class PPBADV3 : public INDI::DefaultDevice
{
    public:
        PPBADV3();

        virtual bool initProperties() override;
        virtual bool updateProperties() override;

        virtual bool ISNewSwitch(const char *dev, const char *name, ISState *states, char *names[], int n) override;
        virtual bool ISNewNumber(const char *dev, const char *name, double values[], char *names[], int n) override;
        virtual bool ISNewText(const char *dev, const char *name, char *texts[], char *names[], int n) override;

    protected:
        const char *getDefaultName() override;
        virtual bool saveConfigItems(FILE *fp) override;

        // Event loop
        virtual void TimerHit() override;

    private:
        struct PowerStatus;
        struct AdjusterStatus;

        class Context
        {
            public:
                void defineProperty(INDI::Property &p) { m_driver->defineProperty(p); }
                void deleteProperty(INDI::Property &p) { m_driver->deleteProperty(p); }
                void saveConfig(INDI::Property &p) { m_driver->saveConfig(p); }
                Link& link() { return m_driver->m_link; }
                const char *deviceName() const { return m_driver->getDeviceName(); }

            private:
                Context(PPBADV3* driver) : m_driver(driver) {}

                PPBADV3* m_driver = nullptr;

            friend class PPBADV3;
        };

        struct SwitchEvent
        {
            Context context;
            const char * deviceName = nullptr;
            const char * propertyName = nullptr;
            ISState * states = nullptr;
            char ** names = nullptr;
            int count = 0;
        };

        struct NumberEvent
        {
            Context context;
            const char * deviceName = nullptr;
            const char * propertyName = nullptr;
            double * values = nullptr;
            char ** names = nullptr;
            int count = 0;
        };

        struct TextEvent
        {
            Context context;
            const char * deviceName = nullptr;
            const char * propertyName = nullptr;
            char ** texts = nullptr;
            char ** names = nullptr;
            int count = 0;
        };

        static constexpr std::uint16_t kDriverVersionMajor = 1;
        static constexpr std::uint16_t kDriverVersionMinor = 0;

        // Port Counts
        static constexpr int POWER_PORT_COUNT = 4;
        static constexpr int ADJUSTER_COUNT = 1;
        static constexpr int DEW_HEATER_COUNT = 2;
        static constexpr int USB_COUNT = 6;

        // Device Communications
        bool handshake();

        // Member variables
        std::optional<Tty> m_tty;
        Link m_link;
        Connection::Serial *m_serialConnection = nullptr;
        bool m_setupComplete = false;


        //======================================================================
        // Components
        //======================================================================

        class Power : public INDI::PowerInterface
        {
            public:
                Power(DefaultDevice *defaultDevice, Link *link);

                bool SetPowerPort(size_t port, bool enabled) override;
                bool SetDewPort(size_t port, bool enabled, double dutyCycle) override;
                bool SetVariablePort(size_t port, bool enabled, double voltage) override;
                bool SetLEDEnabled(bool enabled) override;
                bool SetAutoDewEnabled(size_t port, bool enabled) override;
                bool CyclePower() override;
                bool SetUSBPort(size_t port, bool enabled) override;

                void init(Context &ctx);
                void updateProperties(Context &ctx, bool connected);
                void save(FILE *fp);
                bool onSwitch(SwitchEvent& ev);
                bool onNumber(NumberEvent& ev);
                bool onText(TextEvent& ev);
                bool onTick(Context &ctx);

            private:
                void initPowerInterface();
                void initPowerOnBoot(Context &ctx);
                void initAutoDewSettings(Context &ctx);
                bool processSwitchForPowerOnBoot(SwitchEvent& ev);
                bool processNumberForAutoDew(NumberEvent& ev);
                bool setPowerEnabled(unsigned channel, bool on);
                bool setAdjustableVoltage(unsigned channel, unsigned voltage);
                bool setAdjustableEnabled(unsigned int channel, bool enabled);
                bool doCyclePower();
                bool updatePowerPortStatus();
                void updateAdjusterStatus();
                void updatePowerReadings();
                void updateUsbStatus();
                const char *getDeviceName() const { return m_deviceName.c_str(); }

                INDI::PropertySwitch m_powerOnBoot{POWER_PORT_COUNT + ADJUSTER_COUNT};
                INDI::PropertyNumber globalAutoDewAggr{1};
                INDI::PropertyNumber perPortAutoDewAggr{DEW_HEATER_COUNT};
                std::string m_deviceName;
                Link *m_link = nullptr;
        }
        m_power;

        class Focuser : public INDI::FocuserInterface
        {
        public:
            Focuser(DefaultDevice *defaultDevice, Link *link);

            IPState MoveAbsFocuser(uint32_t targetTicks) override;
            IPState MoveRelFocuser(FocusDirection dir, uint32_t ticks) override;
            bool AbortFocuser() override;
            bool ReverseFocuser(bool enabled) override;
            bool SyncFocuser(uint32_t ticks) override;
            bool SetFocuserBacklash(int32_t steps) override;
            bool SetFocuserBacklashEnabled(bool enabled) override;

            void init(Context &ctx);
            void updateProperties(Context &ctx, bool connected);
            bool onSwitch(SwitchEvent& ev);
            bool onNumber(NumberEvent& ev);
            bool onTick(Context &ctx);
            void save(FILE *fp);

        private:
            enum : unsigned { kMaxSpeed, kMicrosteps, kCurrentLimit, kHoldTorque, kItemCount };

            bool processNumberForSettings(NumberEvent& ev);
            void updateStepperStatus();
            const char *getDeviceName() const { return m_deviceName.c_str(); }

            INDI::PropertyNumber m_settings{kItemCount};
            std::string m_deviceName;
            Link *m_link = nullptr;
        }
        m_focuser;

        class Weather : public INDI::WeatherInterface
        {
        public:
            Weather(DefaultDevice *defaultDevice);
            IPState updateWeather() override { return IPS_OK; }
            void init(Context &ctx);
            void updateProperties(Context &ctx, bool connected);
            bool onNumber(NumberEvent& ev);
            bool onTick(Context &ctx);
            void save(FILE *fp);
        }
        m_weather;

        class System
        {
            public:
                void init(Context &ctx);
                void updateProperties(Context &ctx, bool connected);
                bool onSwitch(SwitchEvent& event);
                void onTick(Context &ctx);

            private:
                enum : unsigned { kVersion, kUptime, kFirmwareItemCount };
                enum : unsigned { kAvgAmps, kAmpHours, kWattHours, kConsumptionItemCount };

                void updateFirmwareVersion(Context &ctx);
                void updateConsumption(Context &ctx);

                INDI::PropertyText m_firmware{kFirmwareItemCount};
                INDI::PropertyText m_uptime{1};
                INDI::PropertyNumber m_consumption{kConsumptionItemCount};
                INDI::PropertySwitch m_reboot{1};
        }
        m_system;

        friend class Context;
};

} // namespace PegasusAstro