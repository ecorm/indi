/*******************************************************************************
  Copyright(c) 2027 Emile Cormier. All rights reserved.

  Common facilities for communicating with Pegasus power box devices.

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

#include "pegasus_comms.h"

#include <charconv>
#include <iomanip>
#include <sstream>
#include <termios.h>

#include "indilogger.h"

namespace PegasusAstro
{

//==============================================================================
// Message
//==============================================================================

//------------------------------------------------------------------------------
Message &Message::operator<<(bool flag)
{
    return *this << (flag ? '1' : '0');
}

//------------------------------------------------------------------------------
Message &Message::operator<<(char c)
{
    m_buffer += kDelimiter;
    m_buffer += c;
    return *this;
}

//------------------------------------------------------------------------------
Message &Message::operator<<(Decimal number)
{
    std::ostringstream oss;
    oss << std::setprecision(number.precision()) << number.value();
    m_buffer += kDelimiter;
    m_buffer += oss.str();
    return *this;
}

//------------------------------------------------------------------------------
Message &Message::operator<<(std::string_view sv)
{
    m_buffer += kDelimiter;
    m_buffer += sv;
    return *this;
}


//==============================================================================
// Parser
//==============================================================================

//------------------------------------------------------------------------------
Parser::Parser(const Message &response)
    : m_text(response.c_str(), response.size()),
      m_response(&response)
{
    if (nextText() != response.opcode())
        fail("mismatched command code");
}

//------------------------------------------------------------------------------
bool Parser::nextFlag()
{
    std::string_view token(nextText());
    if (token == "1")
        return true;
    if (token != "0")
        fail("invalid boolean field");
    return false;
}

//------------------------------------------------------------------------------
std::int32_t Parser::nextInteger()
{
    std::string_view token(nextText());
    std::int32_t n = 0;
    const char *end = token.data() + token.size();
    auto [ptr, ec] = std::from_chars(token.data(), end, n);
    if ((ec != std::errc()) || (ptr != end))
    {
        fail("invalid integer number field");
        return 0;
    }
    return n;
}

//------------------------------------------------------------------------------
float Parser::nextFloat()
{
    std::string_view token(nextText());
    float x = 0;
    const char *end = token.data() + token.size();
    auto [ptr, ec] = std::from_chars(token.data(), end, x);
    if ((ec != std::errc()) || (ptr != end))
    {
        fail("invalid floating point number field");
        return 0;
    }
    return x;
}

//------------------------------------------------------------------------------
std::string_view Parser::nextText()
{
    if (m_done)
    {
        fail("insufficient fields");
        return {};
    }

    auto pos = m_text.find(kDelimiter);
    std::string_view token = m_text.substr(0, pos);
    if (pos == std::string_view::npos)
        m_done = true;
    else
        m_text.remove_prefix(pos + 1);
    return token;
}

//------------------------------------------------------------------------------
void Parser::fail(std::string error)
{
    if (ok())
        m_error = std::move(error);
}


//==============================================================================
// Tty
//==============================================================================

//------------------------------------------------------------------------------
Tty::Tty(int portFD)
    : m_fd(portFD)
{
    m_buffer.reserve(kCapacity);
}

//------------------------------------------------------------------------------
void Tty::drain()
{
    // Consume any leftover read bytes from previous session.
    char buffer[MAXRBUF];
    int nbytes_read = 0;
    tty_read(m_fd, buffer, MAXRBUF, 0, &nbytes_read);
    tcflush(m_fd, TCIOFLUSH);
}

//------------------------------------------------------------------------------
int Tty::write(const Message &command)
{
    // From the PPBADV3 Command Reference:
    //
    //   Serial: input lines are limited to 79 characters. Extra characters are
    //   dropped and the first 79 are still executed.
    //
    // The message size is limited to 77 characters here to ensure that the
    // device interprets the \r\n line ending instead of dropping it.
    if (command.size() > kLineLimit)
    {
        errno = EMSGSIZE;
        return TTY_ERRNO;
    }

    int count = 0;
    tcflush(m_fd, TCIOFLUSH);
    m_buffer = command.view();
    m_buffer += "\r\n";
    return tty_write(m_fd, m_buffer.data(), m_buffer.size(), &count);
}

//------------------------------------------------------------------------------
int Tty::read(Message &response)
{
    m_buffer.resize(kCapacity);
    int count = 0;
    int status = tty_nread_section(m_fd, m_buffer.data(), m_buffer.size(), '\n', kTimeout, &count);
    tcflush(m_fd, TCIOFLUSH);
    if (status != TTY_OK)
    {
        m_buffer.clear();
        response.fail(status);
        return status;
    }

    if (count < 2)
    {
        m_buffer.clear();
        errno = ENOMSG;
        response.fail(TTY_ERRNO);
        return status;
    }

    // Strip line ending
    m_buffer.resize(count - 1);
    if (*(--m_buffer.end()) == '\r')
        m_buffer.resize(count - 2);

    response.assign(m_buffer);
    m_buffer.clear();
    return status;
}


//==============================================================================
// Device
//==============================================================================

//------------------------------------------------------------------------------
void Device::drain()
{
    if (m_tty)
        m_tty->drain();
}

//------------------------------------------------------------------------------
bool Device::send(const Message &command)
{
    LOGF_DEBUG("CMD <%s>", command.c_str());

    if (!m_tty)
        return failErrno(ENODEV);

    if (int status = m_tty->write(command); status != TTY_OK)
        return failTty(status);

    return true;
}

//------------------------------------------------------------------------------
Message Device::request(const Message &command)
{
    LOGF_DEBUG("CMD <%s>", command.c_str());

    Message response;
    response.setOpcode(command.opcode());

    if (!m_tty)
    {
        failErrno(ENODEV);
        return response.fail(TTY_ERRNO);
    }

    int status = TTY_OK;

    for (int i = 0; i < 2; i++)
    {
        status = m_tty->write(command);
        if (status != TTY_OK)
            continue;

        status = m_tty->read(response);
        if (status == TTY_OK)
            break;
    }

    if (status != TTY_OK)
    {
        failTty(status);
        return response.fail(status);
    }

    if (response == ">>")
    {
        failErrno(ENOTSUP);
        return response.fail(TTY_ERRNO);
    }

    LOGF_DEBUG("RES <%s>", response.c_str());
    return response;
}

//------------------------------------------------------------------------------
const char *Device::getDeviceName()
{
    return m_deviceName;
}

//------------------------------------------------------------------------------
bool Device::failTty(int ttyErrorCode)
{
    char reason[256];
    tty_error_msg(ttyErrorCode, reason, sizeof(reason));
    LOGF_ERROR("Serial TTY error: %s", reason);
    return false;
}

//------------------------------------------------------------------------------
bool Device::failErrno(int errnoCode)
{
    errno = errnoCode;
    return failTty(TTY_ERRNO);
}

//------------------------------------------------------------------------------
bool Device::check(const Parser &p)
{
    if (!p.ok())
    {
        LOGF_WARN("Invalid <%s> response to <%s> command: %s",
                  p.response().c_str(), p.response().opcode().c_str(), p.error().c_str());
        return false;
    }
    return true;
}

} // namespace PegasusAstro
