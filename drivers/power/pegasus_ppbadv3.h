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

#pragma once

#include "pegasus_gen3.h"

namespace PegasusAstro
{

//==============================================================================
// PPBADV3 Device Driver
//==============================================================================

class PPBADV3 : public Device
{
    public:
        PPBADV3();

    private:
        static DeviceConfig config();
};

} // namespace PegasusAstro