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

        virtual bool ISNewSwitch(const char *dev, const char *name, ISState *states, char *names[], int n) override;
        virtual bool ISNewNumber(const char *dev, const char *name, double values[], char *names[], int n) override;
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
        struct PowerStatus;
        struct AdjusterStatus;

        // Port Counts
        static constexpr int POWER_PORT_COUNT = 4;
        static constexpr int ADJUSTER_COUNT = 1;
        static constexpr int DEW_HEATER_COUNT = 2;
        static constexpr int USB_COUNT = 6;

        // Device Communications
        bool handshake();

        // Updates
        bool updateFirmwareVersion();
        bool updatePowerPortStatus();
        bool updateAdjusterStatus();
        bool updatePowerConsumption();
        bool updateStepperStatus();
        bool updateUsbStatus();
        bool updatePowerReadings();
        bool updateEnvironmentReadings();

        // Power
        bool setPowerEnabled(unsigned channel, bool on);
        bool getPowerOnBoot();
        bool doCyclePower();

        // Adjustable Output
        bool setAdjustableVoltage(unsigned channel, unsigned voltage);
        bool setAdjustableEnabled(unsigned channel, bool enabled);

        // Member variables
        std::optional<Tty> m_tty;
        std::optional<Device> m_device;
        Connection::Serial *m_serialConnection = nullptr;
        bool m_setupComplete = false;


        //======================================================================
        // Property Wrappers
        //======================================================================

        struct RebootProp
        {
            INDI::PropertySwitch prop{1};
            void init(const char *deviceName);
            bool onSwitch(const char *name, Device &device);
        }
        m_reboot;

        struct ConsumptionProp
        {
            enum : unsigned { kAvgAmps, kAmpHours, kWattHours, kItemCount };
            INDI::PropertyNumber prop{kItemCount};
            void init(const char *deviceName);
            void update(std::array<float, kItemCount> stats);
        }
        m_consumption;

        struct PowerOnBootProp
        {
            INDI::PropertySwitch prop{POWER_PORT_COUNT + ADJUSTER_COUNT};
            void init(const char *deviceName, const char *tab);
            bool onSwitch(const char *name, ISState * states, char * names[], int n, Device &device);
            void save(FILE *fp);
        }
        m_powerOnBoot;

        struct AutoDewAggressivenessProp
        {
            INDI::PropertyNumber global{1};
            INDI::PropertyNumber perPort{DEW_HEATER_COUNT};
            void init(const char *deviceName, const char *tab);
            bool onNumber(const char *name, double values[], char * names[], int n, Device &device);
            void save(FILE *fp);
        }
        m_autoDewAggressiveness;

        struct FocuserSettingsProp
        {
            enum : unsigned { kMaxSpeed, kMicrosteps, kCurrentLimit, kHoldTorque, kItemCount };
            INDI::PropertyNumber prop{kItemCount};
            void init(const char *deviceName);
            bool onNumber(const char *name, double values[], char * names[], int n, Device &device);
            void save(FILE *fp);
        }
        m_focuserSettings;

        struct FirmwareProp
        {
            enum : unsigned { kVersion, kUptime, kItemCount };
            INDI::PropertyText prop{kItemCount};
            void init(const char *deviceName);
            void setVersion(const std::string& version);
            void updateUptime(const std::string& uptime);
        }
        m_firmware;
};

} // namespace PegasusAstro