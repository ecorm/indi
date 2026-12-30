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
#include "pegasus_gen3.h"

#include <cstdint>
#include <optional>

//------------------------------------------------------------------------------
namespace Connection
{
class Serial;
}

namespace PegasusAstro
{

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