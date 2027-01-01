/*******************************************************************************
  Copyright(c) 2027 Emile Cormier. All rights reserved.

  Pegasus Pocket Box Advance Gen 3 Driver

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
#include <memory>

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
// PPBADV3 Device Driver
//==============================================================================

PPBADV3::PPBADV3() : Device(config()) {}

PPBADV3::Config PPBADV3::config()
{
    Config config;

    config.deviceName = "PPBAdvanceV3";
    config.driverVersionMajor = 1;
    config.driverVersionMinor = 0;

    config.power.dcPortCount       = 4;
    config.power.adjusters         = {{"Adj 5-19V", "%.1f", 5, 19, 1, 12}};
    config.power.powerCycleMsDelay = 1000;
    config.power.dewHeaterCount    = 2;
    config.power.usbPortCount      = 6;

    return config;
}

} // namespace PegasusAstro
