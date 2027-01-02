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

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <map>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "defaultdevice.h"
#include "connectionplugins/connectionserial.h"
#include "indicom.h"
#include "indifocuserinterface.h"
#include "indipowerinterface.h"
#include "indiweatherinterface.h"

namespace PegasusAstro
{

//==============================================================================
// Device Communications
//==============================================================================

//------------------------------------------------------------------------------
class Opcode
{
    public:
        Opcode(const char *code) : m_code(code) {}

        Opcode(std::string code) : m_code(std::move(code)) {}

        Opcode(const char *code, std::size_t channel) : Opcode(std::string(code), channel) {}

        Opcode(std::string prefix, std::size_t channel) : m_code(std::move(prefix) + std::to_string(channel + 1)) {}

        std::string &&code() && { return std::move(m_code); }

    private:
        std::string m_code;
};

//------------------------------------------------------------------------------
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

//------------------------------------------------------------------------------
class Message
{
    public:
        Message() = default;

        template <typename... Args>
        Message(const char* opcode, Args &&...args)
            : Message(Opcode(opcode), std::forward<Args>(args)...)
        {}

        template <typename... Args>
        Message(Opcode code, Args &&...args)
            : m_opcode(std::move(code).code())
        {
            m_buffer = m_opcode;
            if constexpr (sizeof...(Args) != 0)
                (*this << ... << args);
        }

        const std::string &opcode() const { return m_opcode; }

        void setOpcode(std::string code) { m_opcode = std::move(code); }

        bool ok() const { return m_status == 0; }

        int status() const { return m_status; }

        unsigned size() const { return m_buffer.size(); }

        const char * c_str() const { return m_buffer.c_str(); }

        std::string_view view() const { return m_buffer; }

        void assign(std::string_view sv) { m_buffer = sv; }

        void clear()
        {
            m_buffer.clear();
            m_status = 0;
        }

        Message &fail(int ttyErrorCode) { m_status = ttyErrorCode; return *this; }

        Message &operator<<(bool flag);

        Message &operator<<(char c);

        template <typename T, std::enable_if_t<std::is_integral_v<T>, bool> = 0>
        Message &operator<<(T number)
        {
            m_buffer += kDelimiter;
            m_buffer += std::to_string(number);
            return *this;
        }

        template <typename T, std::enable_if_t<std::is_floating_point_v<T>, bool> = 0>
        Message &operator<<(T)
        {
            static_assert(!std::is_floating_point_v<T>, "Use Decimal to insert floating point values");
            return *this;
        }

        Message &operator<<(Decimal number);

        Message &operator<<(std::string_view sv);

        bool operator==(const char *str) const { return m_buffer == str; }

        bool operator!=(const char *str) const { return m_buffer != str; }

        bool operator==(std::string_view sv) const { return m_buffer == sv; }

        bool operator!=(std::string_view sv) const { return m_buffer != sv; }

        bool operator==(const Message &rhs) const { return m_buffer == rhs.m_buffer; }

        bool operator!=(const Message &rhs) const { return m_buffer != rhs.m_buffer; }

    private:
        static constexpr char kDelimiter = ':';
        std::string m_buffer;
        std::string m_opcode;
        int m_status = 0;
};


//------------------------------------------------------------------------------
class Parser
{
    public:
        // TODO: Consider making Parser take ownership of the Message.
        explicit Parser(const Message &response);

        // The message must outlive the parser and returned views.
        explicit Parser(Message &&) = delete;

        bool nextFlag();

        std::int32_t nextInteger();

        float nextFloat();

        std::string_view nextText();

        void skip() { nextText(); }

        void fail(std::string error);

        bool ok() const { return m_error.empty(); }

        const Message &response() const { return *m_response; }

        const std::string &error() const { return m_error; }

        Parser &operator>>(bool &flag) { flag = nextFlag(); return *this; }

        Parser &operator>>(std::vector<bool>::reference flag) { flag = nextFlag(); return *this; }

        template <typename T, std::enable_if_t<std::is_integral_v<T>, bool> = 0>
        Parser & operator>>(T &number)
        {
            number = nextInteger();
            return *this;
        }

        template <typename T, std::enable_if_t<std::is_floating_point_v<T>, bool> = 0>
        Parser & operator>>(T &number)
        {
            number = nextFloat();
            return *this;
        }

        Parser &operator>>(std::string_view &text) { text = nextText(); return *this; }

        Parser &operator>>(std::string &text) { text = nextText(); return *this; }

        Parser &operator>>(decltype(std::ignore)) { skip(); return *this; }

        template <typename T, std::size_t N>
        Parser &operator>>(std::array<T, N> &array)
        {
            for (auto &elem : array)
                *this >> elem;
            return *this;
        }

        template <typename T>
        Parser &operator>>(std::vector<T> &vector)
        {
            if constexpr (std::is_same_v<T, bool>)
            {
                // vector<bool> returns a proxy object
                for (auto elem : vector)
                    *this >> elem;
            }
            else
            {
                for (auto &elem : vector)
                    *this >> elem;
            }
            return *this;
        }

        template <typename T, std::enable_if_t<!std::is_arithmetic_v<T>, bool> = 0>
        Parser & operator>>(T &object) { object.parse(*this); return *this; }

    private:
        static constexpr char kDelimiter = ':';

        std::string m_error;
        std::string_view m_text;
        const Message* m_response = nullptr;
        bool m_done = false;
};

//------------------------------------------------------------------------------
class Tty
{
    public:
        explicit Tty(int portFD);

        void drain();

        int write(const Message &command);

        int read(Message &response);

    private:
        static constexpr unsigned kLineLimit = 77;
        static constexpr unsigned kCapacity = kLineLimit + sizeof('\r') + sizeof('\n');
        static constexpr char kDelimiter = ':';
        static constexpr int kTimeout = 3;
        std::string m_buffer;
        int m_fd{0};
};

//-----------------------------------------------------------------------------
enum class Outcome
{
    unchanged,
    changed,
    failed
};

//-----------------------------------------------------------------------------
class Link
{
    public:
        void setDeviceName(std::string deviceName) { m_deviceName = std::move(deviceName); }

        void connect(Tty *tty)
        {
            m_tty = tty;
            m_responseCache.clear();
        }

        void drain();

        bool send(const Message &command);

        Message request(const Message &command);

        template <typename... Args>
        bool control(Opcode opcode, Args&&... args)
        {
            Message command(std::move(opcode), std::forward<Args>(args)...);
            Message response = request(command);
            if (!response.ok())
                return false;

            if (response != command)
            {
                errno = EBADMSG;
                failTty(TTY_ERRNO);
                return false;
            }

            return true;
        }

        template <typename T>
        bool query(T &info)
        {
            return query({info.opcode()}, info);
        }

        template <typename T>
        bool query(Opcode opcode, T &info)
        {
            Message response = request(Message(opcode));
            if (!response.ok())
                return false;

            Parser fields(response);
            fields >> info;
            if (!check(fields))
                return false;

            return true;
        }

        template <typename T>
        Outcome poll(T &status)
        {
            Message command(status.opcode());
            Message response = request(command);
            Message &cachedResponse = m_responseCache[command.opcode()];

            if (!response.ok())
            {
                cachedResponse.clear();
                return Outcome::failed;
            }

            if (response == cachedResponse)
                return Outcome::unchanged;

            Parser fields(response);
            fields >> status;
            if (!check(fields))
            {
                cachedResponse.clear();
                return Outcome::failed;
            }

            cachedResponse = std::move(response);
            return Outcome::changed;
        }

        void forget(const std::string& opcode) { m_responseCache.erase(opcode); }

    private:
        const char *getDeviceName() { return m_deviceName.c_str(); }
        bool failTty(int ttyErrorCode);
        bool failErrno(int errnoCode);
        bool check(const Parser &fields);

        std::map<std::string, Message> m_responseCache;
        std::string m_deviceName;
        Tty *m_tty{nullptr};
};


//==============================================================================
// Device Context
//==============================================================================

//-----------------------------------------------------------------------------
class IDeviceContextProvider
{
    public:
        virtual void defineProperty(INDI::Property &) = 0;
        virtual void deleteProperty(INDI::Property &) = 0;
        virtual void saveConfig(INDI::Property &) = 0;
        virtual const char *getName() const = 0;
};

//-----------------------------------------------------------------------------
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

        Link& link() { return *m_link; }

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
        bool query(T &info) { return m_link->query(info); }

        template <typename T>
        bool query(Opcode opcode, T &info) { return m_link->query(std::move(opcode), info); }

        template <typename T>
        Outcome poll(T &status) { return m_link->poll(status); }

    private:
        INDI::DefaultDevice *m_base = nullptr;
        IDeviceContextProvider *m_provider = nullptr;
        Link* m_link = nullptr;
};


//==============================================================================
// ISNewSwitch/ISNewNumber/ISNewText Event Parameter Bundles
//==============================================================================

//------------------------------------------------------------------------------
template <typename T>
class Range
{
public:
    Range(T* data, int size) : m_data(data), m_size(size) {}

    T* data() { return m_data; }

    std::size_t size() const { return m_size; }

    T* begin() { return m_data; }

    T* end() { return m_data + m_size; }

    T& at(std::size_t index)
    {
        if (index > m_size)
            throw std::out_of_range("PegasusAstro::Range::at");
        return m_data[index];
    }

private:
    T* m_data = nullptr;
    std::size_t m_size = 0;
};

//------------------------------------------------------------------------------
template <typename T>
struct Event
{
public:
    Event(const char *dev, const char *name, T *values, char **names, int n)
        : m_device(dev),
          m_name(name),
          m_values(values),
          m_keys(names),
          m_count(n)
    {}

    const char *device() const { return m_device; }

    const char *name() const { return m_name; }

    Range<T> values() const { return {m_values, m_count}; }

    Range<char*> keys() const { return {m_keys, m_count}; }

    std::size_t size() const { return m_count; }

    int count() const { return m_count; }

    template <typename P>
    bool matches(const P& property) { return property.isNameMatch(m_name); }

    template <typename P>
    void update(P &property) { property.update(m_values, m_keys, m_count); }

private:
    const char * m_device = nullptr;
    const char * m_name = nullptr;
    T * m_values = nullptr;
    char ** m_keys = nullptr;
    int m_count = 0;
};

using SwitchEvent = Event<ISState>;
using NumberEvent = Event<double>;
using TextEvent = Event<char *>;


//==============================================================================
// Components
//==============================================================================

//------------------------------------------------------------------------------
struct PowerConfig
{
    struct AdjustableConfig
    {
        std::string label;
        std::string format = "%.1f";
        float min = 5;
        float max = 12;
        float step = 1;
        float initial = 12;
    };

    unsigned dcPortCount = 0;
    std::vector<AdjustableConfig> adjusters;
    uint16_t powerCycleMsDelay = 1000;
    unsigned dewHeaterCount = 0;
    unsigned usbPortCount = 0;

    uint32_t capabilities() const;
};

//------------------------------------------------------------------------------
class Power : public INDI::PowerInterface
{
    public:
        using Config = PowerConfig;

        Power(DeviceContext device, const Config& config);

        void init();
        void update(bool connected);
        void poll();
        void save(FILE *fp);
        bool onSwitch(SwitchEvent& ev);
        bool onNumber(NumberEvent& ev);
        bool onText(TextEvent& ev);

    private:
        struct PowerStatus
        {
            std::vector<bool> dcOn;
            std::vector<bool> adjustableOn;
            std::vector<unsigned> dewLevels;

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

        // Needed for logging macros
        const char *getDeviceName() const { return m_device.name(); }

        // Power Interface
        void initPowerInterface();
        void pollPowerPorts();

        // DC Ports
        bool SetPowerPort(size_t port, bool enabled) override;
        bool setDcEnabled(unsigned channel, bool on);

        // Adjustable Ports
        void pollAdjusters();
        bool SetVariablePort(size_t port, bool enabled, double voltage) override;
        bool setAdjusterVoltage(unsigned channel, unsigned voltage);
        bool setAdjusterEnabled(unsigned int channel, bool enabled);

        // Power On Boot
        void initPowerOnBoot();
        void updatePowerOnBoot();
        bool processSwitchForPowerOnBoot(SwitchEvent& ev);

        // Power Cycle
        bool CyclePower() override;

        // LED
        bool SetLEDEnabled(bool enabled) override;

        // Power Readings
        void pollPowerReadings();

        // Dew Heaters
        void initExtraDewSettings();
        void updateAutoDewSettings();
        bool SetDewPort(size_t port, bool enabled, double dutyCycle) override;
        bool SetAutoDewEnabled(size_t port, bool enabled) override;
        bool processNumberForAutoDew(NumberEvent& ev);
        bool processSwitchForPersistDewLevels(SwitchEvent& ev);

        // PWM
        void initPwm();
        void updatePwm();
        bool processNumberForPwmFreq(NumberEvent& ev);

        // USB Ports
        bool SetUSBPort(size_t port, bool enabled) override;

        // USB Power On Boot
        void initUsbPowerOnBoot();
        void updateUsbPowerOnBoot();
        void pollUsb();
        bool processSwitchForUsbPowerOnBoot(SwitchEvent& ev);

        Config m_config;
        DeviceContext m_device;
        PowerStatus m_powerStatus;
        AdjusterStatus m_adjusterStatus;
        UsbStatus m_usbStatus;
        INDI::PropertySwitch m_dcPowerOnBoot;
        INDI::PropertySwitch m_adjusterPowerOnBoot;
        INDI::PropertySwitch m_usbPowerOnBoot;
        INDI::PropertySwitch m_saveStartupDewLevels{1};
        INDI::PropertyNumber m_globalAutoDewAggr{1};
        INDI::PropertyNumber m_perPortAutoDewAggr;
        INDI::PropertyNumber m_pwmFrequency{1};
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
        void update(bool connected);
        void poll();
        void save(FILE *fp);
        bool onSwitch(SwitchEvent& ev);
        bool onNumber(NumberEvent& ev);

    private:
        enum : unsigned { kMaxSpeed, kMicrosteps, kCurrentLimit, kHoldTorque, kItemCount };

        // Needed for logging macros
        const char *getDeviceName() const { return m_device.name(); }

        bool processNumberForSettings(NumberEvent& ev);

        INDI::PropertyNumber m_settings{kItemCount};
        DeviceContext m_device;
};

//------------------------------------------------------------------------------
class Weather : public INDI::WeatherInterface
{
    public:
        Weather(DeviceContext device);

        IPState updateWeather() override;

        void init();
        void update(bool connected);
        void save(FILE *fp);
        bool onSwitch(SwitchEvent& ev);
        bool onNumber(NumberEvent& ev);

    private:
        static constexpr const char *kGroupLabel = "Environment";
        DeviceContext m_device;
};

//------------------------------------------------------------------------------
class System
{
    public:
        System(DeviceContext device);

        void init();
        void update(bool connected, const std::string& deviceIdentifier);
        bool onSwitch(SwitchEvent& event);
        void poll();

    private:
        enum : unsigned { kFirmware, kSerial, kRevision, kUptime, kInfoItemCount };
        enum : unsigned { kAvgAmps, kAmpHours, kWattHours, kConsumptionItemCount };

        // Needed for logging macros
        const char *getDeviceName() const { return m_device.name(); }

        void updateDeviceInfo(const std::string &deviceIdentifier);

        static constexpr const char *kDeviceGroupTab = "Device";
        INDI::PropertySwitch m_reboot{1};
        INDI::PropertyText m_info{kInfoItemCount};
        INDI::PropertyText m_uptime{1};
        INDI::PropertyNumber m_consumption{kConsumptionItemCount};
        DeviceContext m_device;
};


//======================================================================
// Composite Device
//======================================================================

//------------------------------------------------------------------------------
struct DeviceConfig
{
    std::string deviceName;
    uint16_t driverVersionMajor = 0;
    std::uint16_t driverVersionMinor = 0;
    PowerConfig power;
};

//------------------------------------------------------------------------------
class Device : public INDI::DefaultDevice
{
    public:
        using Config = DeviceConfig;

        explicit Device(const Config& config);

    protected:
        virtual bool initProperties() override;
        virtual bool updateProperties() override;
        virtual bool ISNewSwitch(const char *dev, const char *name, ISState *states, char *names[], int n) override;
        virtual bool ISNewNumber(const char *dev, const char *name, double values[], char *names[], int n) override;
        virtual bool ISNewText(const char *dev, const char *name, char *texts[], char *names[], int n) override;
        const char *getDefaultName() override;
        virtual bool saveConfigItems(FILE *fp) override;
        virtual void TimerHit() override;

    private:
        class ContextProvider : public IDeviceContextProvider
        {
            public:
                explicit ContextProvider(Device *device) : m_device(device) {}

            private:
                void defineProperty(INDI::Property &p) override { m_device->defineProperty(p); }
                void deleteProperty(INDI::Property &p) override { m_device->deleteProperty(p); }
                void saveConfig(INDI::Property &p) override { m_device->saveConfig(p); }
                const char *getName() const override { return m_device->getDeviceName(); }

                Device* m_device = nullptr;
        };

        bool handshake();

        // Uncomment to give enough time for a debugger to attach before
        // initialization code is run.
        struct Delay
        {
            Delay() {usleep(1000000);}
        } m_delay;

        Config m_config;
        std::string m_deviceName;
        std::string m_deviceId;
        ContextProvider m_contextProvider;
        std::optional<Tty> m_tty;
        Link m_link;
        std::optional<Connection::Serial> m_serialConnection;
        bool m_setupComplete = false;

        Power m_power;
        Focuser m_focuser;
        Weather m_weather;
        System m_system;

        friend class ContextProvider;
};

} // namespace PegasusAstro
