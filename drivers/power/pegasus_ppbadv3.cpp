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

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <termios.h>
#include <sys/ioctl.h>

#include "connectionplugins/connectionserial.h"

namespace PegasusAstro
{

namespace
{

//==============================================================================
// Global driver singleton
//==============================================================================
std::unique_ptr<PegasusAstro::PPBADV3> ppbadv3(new PegasusAstro::PPBADV3());

}

//==============================================================================
// PPBADV3
//==============================================================================

//------------------------------------------------------------------------------
PPBADV3::PPBADV3() :
    INDI::DefaultDevice(),
    m_contextProvider(this),
    m_power(DeviceContext{this, m_contextProvider, m_link}, powerConfig()),
    m_focuser(DeviceContext{this, m_contextProvider, m_link}),
    m_weather(DeviceContext{this, m_contextProvider, m_link}),
    m_system(DeviceContext{this, m_contextProvider, m_link})
{
    setVersion(kDriverVersionMajor, kDriverVersionMinor);
    // Uncomment to give enough time for a debugger to attach before
    // initialization code is run.
    // usleep(1000000);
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
    m_link.setDeviceName(getDeviceName());
    m_link.connect(&m_tty.value());

    Message response = m_link.request("P#");

    // Check device identification
    if (response.view().find("PPBADV3") == std::string_view::npos)
    {
        LOG_ERROR("Device not recognized as PPBADV3. Please check connection.");
        return false;
    }

    m_setupComplete = false;
    return true;
}


//------------------------------------------------------------------------------
bool PPBADV3::ISNewSwitch(const char * dev, const char * name, ISState * states, char * names[], int n)
{
    if (dev && std::string_view(dev) == getDeviceName())
    {
        SwitchEvent event{dev, name, states, names, n};

        if (m_power.onSwitch(event))
            return true;
        if (m_focuser.onSwitch(event))
            return true;
        if (m_system.onSwitch(event))
            return true;
    }

    return DefaultDevice::ISNewSwitch(dev, name, states, names, n);
}

//------------------------------------------------------------------------------
bool PPBADV3::ISNewNumber(const char * dev, const char * name, double values[], char * names[], int n)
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
bool PPBADV3::ISNewText(const char * dev, const char * name, char * texts[], char * names[], int n)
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
bool PPBADV3::saveConfigItems(FILE * fp)
{
    INDI::DefaultDevice::saveConfigItems(fp);
    m_power.save(fp);
    m_focuser.save(fp);
    m_weather.save(fp);
    return true;
}

//------------------------------------------------------------------------------
void PPBADV3::TimerHit()
{
    if (!isConnected() || m_setupComplete == false)
    {
        SetTimer(getCurrentPollingPeriod());
        return;
    }

    if (m_power.onTick())
    {
        m_focuser.onTick();
        m_weather.onTick();
        m_system.onTick();
    }

    SetTimer(getCurrentPollingPeriod());
}

//------------------------------------------------------------------------------
PowerConfig PPBADV3::powerConfig()
{
    PowerConfig config;

    config.powerPortCount           = 4;
    config.adjusters                = {{5, 19, 1, 12, "%.1f"}};
    config.powerCycleMsDelay        = 1000;
    config.dewHeaterCount           = 2;
    config.usbPortCount             = 6;
    config.hasPerPortCurrent        = false;
    config.hasOvervoltageProtection = false;

    return config;
}

//------------------------------------------------------------------------------
bool PPBADV3::initProperties()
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
bool PPBADV3::updateProperties()
{
    INDI::DefaultDevice::updateProperties();

    bool connected = isConnected();

    m_power.updateProperties(connected);
    m_focuser.updateProperties(connected);
    m_weather.updateProperties(connected);
    m_system.updateProperties(connected);

    m_setupComplete = isConnected();

    return true;
}

} // namespace PegasusAstro
