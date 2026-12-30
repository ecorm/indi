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
#include <vector>

//------------------------------------------------------------------------------
namespace Connection
{
class Serial;
}

namespace PegasusAstro
{

class IDeviceContextProvider
{
    public:
        virtual void defineProperty(INDI::Property &) = 0;
        virtual void deleteProperty(INDI::Property &) = 0;
        virtual void saveConfig(INDI::Property &) = 0;
        virtual const char *getName() const = 0;
};

class DeviceContext
{
    public:
        DeviceContext(INDI::DefaultDevice *base, IDeviceContextProvider &provider, Link& link)
            : m_base(base),
              m_provider(&provider),
              m_link(&link)
        {}

        void defineProperty(INDI::Property &p) { return m_provider->defineProperty(p); }

        void deleteProperty(INDI::Property &p) { return m_provider->deleteProperty(p); }

        void saveConfig(INDI::Property &p)  { return m_provider->saveConfig(p); }

        const char *name() const { return m_provider->getName(); }

        INDI::DefaultDevice * base() { return m_base; }

        Link& link()  { return *m_link; }

        template <typename... Args>
        bool control(const char* opcode, Args&&... args)
        {
            return m_link->control(opcode, std::forward<Args>(args)...);
        }

        template <typename... Args>
        bool control(Opcode opcode, Args&&... args)
        {
            return m_link->control(std::move(opcode), std::forward<Args>(args)...);
        }

        template <typename T>
        std::optional<bool> query(T &status) { return m_link->query(status); }

        template <typename T>
        std::optional<bool> poll(T &status) { return m_link->query(status); }

    private:
        INDI::DefaultDevice *m_base = nullptr;
        IDeviceContextProvider *m_provider = nullptr;
        Link* m_link = nullptr;
};

struct SwitchEvent
{
    const char * deviceName = nullptr;
    const char * propertyName = nullptr;
    ISState * states = nullptr;
    char ** names = nullptr;
    int count = 0;
};

struct NumberEvent
{
    const char * deviceName = nullptr;
    const char * propertyName = nullptr;
    double * values = nullptr;
    char ** names = nullptr;
    int count = 0;
};

struct TextEvent
{
    const char * deviceName = nullptr;
    const char * propertyName = nullptr;
    char ** texts = nullptr;
    char ** names = nullptr;
    int count = 0;
};


//==============================================================================
// Components
//==============================================================================

//------------------------------------------------------------------------------
struct PowerConfig
{
    struct AdjustableConfig
    {
        float min = 5;
        float max = 12;
        float step = 1;
        float initial = 12;
        const char *format = "%.1f";
    };

    unsigned powerPortCount = 0;
    std::vector<AdjustableConfig> adjusters;
    uint16_t powerCycleMsDelay = 1000;
    unsigned dewHeaterCount = 0;
    unsigned usbPortCount = 0;
    bool hasPowerReadings = false;
    bool hasPerPortCurrent = false;
    bool hasAutoDew = false;
    bool hasOvervoltageProtection = false;

    uint32_t capabilities() const;
};

//------------------------------------------------------------------------------
class Power : public INDI::PowerInterface
{
    public:
        using Config = PowerConfig;

        Power(DeviceContext device, const Config& config);

        bool SetPowerPort(size_t port, bool enabled) override;
        bool SetDewPort(size_t port, bool enabled, double dutyCycle) override;
        bool SetVariablePort(size_t port, bool enabled, double voltage) override;
        bool SetLEDEnabled(bool enabled) override;
        bool SetAutoDewEnabled(size_t port, bool enabled) override;
        bool CyclePower() override;
        bool SetUSBPort(size_t port, bool enabled) override;

        void init();
        void updateProperties(bool connected);
        void save(FILE *fp);
        bool onSwitch(SwitchEvent& ev);
        bool onNumber(NumberEvent& ev);
        bool onText(TextEvent& ev);
        bool onTick();

    private:
        struct PowerStatus
        {
            std::vector<bool> portOn;
            std::vector<bool> adjustableOn;
            std::vector<unsigned> dewLevel;

            constexpr const char *opcode() { return "PA"; }
            explicit PowerStatus(const PowerConfig &config);
            void parse(Parser &in);
        };

        struct AdjusterStatus
        {
            std::vector<unsigned> voltage;
            std::vector<bool> on;

            constexpr const char *opcode() { return "AJ"; }
            explicit AdjusterStatus(unsigned adjusterCount);
            void parse(Parser &in);
        };

        struct UsbStatus
        {
            std::vector<bool> on;

            constexpr const char *opcode() { return "UA"; }
            explicit UsbStatus(unsigned usbCount);
            void parse(Parser &in);
        };

        void initPowerInterface();
        void initPowerOnBoot();
        void initAutoDewSettings();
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
        const char *getDeviceName() const { return m_device.name(); }

        Config m_config;
        DeviceContext m_device;
        PowerStatus m_powerStatus;
        AdjusterStatus m_adjusterStatus;
        UsbStatus m_usbStatus;
        INDI::PropertySwitch m_powerOnBoot;
        INDI::PropertyNumber m_globalAutoDewAggr{1};
        INDI::PropertyNumber m_perPortAutoDewAggr;
};

//------------------------------------------------------------------------------
class Focuser : public INDI::FocuserInterface
{
    public:
        explicit Focuser(DeviceContext device);

        IPState MoveAbsFocuser(uint32_t targetTicks) override;
        IPState MoveRelFocuser(FocusDirection dir, uint32_t ticks) override;
        bool AbortFocuser() override;
        bool ReverseFocuser(bool enabled) override;
        bool SyncFocuser(uint32_t ticks) override;
        bool SetFocuserBacklash(int32_t steps) override;
        bool SetFocuserBacklashEnabled(bool enabled) override;

        void init();
        void updateProperties(bool connected);
        bool onSwitch(SwitchEvent& ev);
        bool onNumber(NumberEvent& ev);
        bool onTick();
        void save(FILE *fp);

    private:
        enum : unsigned { kMaxSpeed, kMicrosteps, kCurrentLimit, kHoldTorque, kItemCount };

        bool processNumberForSettings(NumberEvent& ev);
        void updateStepperStatus();
        const char *getDeviceName() const { return m_device.name(); }

        INDI::PropertyNumber m_settings{kItemCount};
        DeviceContext m_device;
};

//------------------------------------------------------------------------------
class Weather : public INDI::WeatherInterface
{
    public:
        Weather(DeviceContext device);

        IPState updateWeather() override { return IPS_OK; }

        void init();
        void updateProperties(bool connected);
        bool onNumber(NumberEvent& ev);
        bool onTick();
        void save(FILE *fp);

    private:
        DeviceContext m_device;
};

//------------------------------------------------------------------------------
class System
{
    public:
        System(DeviceContext device);

        void init();
        void updateProperties(bool connected);
        bool onSwitch(SwitchEvent& event);
        void onTick();

    private:
        enum : unsigned { kVersion, kUptime, kFirmwareItemCount };
        enum : unsigned { kAvgAmps, kAmpHours, kWattHours, kConsumptionItemCount };

        void updateFirmwareVersion();
        void updateConsumption();
        const char *getDeviceName() const { return m_device.name(); }

        INDI::PropertyText m_firmware{kFirmwareItemCount};
        INDI::PropertyText m_uptime{1};
        INDI::PropertyNumber m_consumption{kConsumptionItemCount};
        INDI::PropertySwitch m_reboot{1};
        DeviceContext m_device;
};


//======================================================================
// Composite Driver
//======================================================================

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
        class ContextProvider : public IDeviceContextProvider
        {
            public:
                explicit ContextProvider(PPBADV3 *device) : m_device(device) {}

            private:
                void defineProperty(INDI::Property &p) override { m_device->defineProperty(p); }
                void deleteProperty(INDI::Property &p) override { m_device->deleteProperty(p); }
                void saveConfig(INDI::Property &p) override { m_device->saveConfig(p); }
                const char *getName() const override { return m_device->getDeviceName(); }

                PPBADV3* m_device = nullptr;
        };

        static PowerConfig powerConfig();

        bool handshake();

        static constexpr std::uint16_t kDriverVersionMajor = 1;
        static constexpr std::uint16_t kDriverVersionMinor = 0;

        ContextProvider m_contextProvider;
        std::optional<Tty> m_tty;
        Link m_link;
        Connection::Serial *m_serialConnection = nullptr;
        bool m_setupComplete = false;

        Power m_power;
        Focuser m_focuser;
        Weather m_weather;
        System m_system;

        friend class ContextProvider;
};

} // namespace PegasusAstro