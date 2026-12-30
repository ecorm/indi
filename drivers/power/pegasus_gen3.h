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

#include "indicom.h"

namespace PegasusAstro
{

//------------------------------------------------------------------------------
class Opcode
{
    public:
        Opcode(std::string code) : m_code(std::move(code)) {}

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
class Link
{
    public:
        void setDeviceName(std::string deviceName) { m_deviceName = std::move(deviceName); }

        void connect(Tty *tty) { m_tty = tty; }

        void drain();

        bool send(const Message &command);

        Message request(const Message &command);

        template <typename... Args>
        bool control(const char* opcode, Args&&... args)
        {
            return control(Opcode(opcode), std::forward<Args>(args)...);
        }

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
        std::optional<bool> query(T &status)
        {
            Message response = request(Message(status.opcode()));
            if (!response.ok())
                return false;

            Parser fields(response);
            fields >> status;
            if (!check(fields))
                return false;

            return std::nullopt;
        }

        template <typename T>
        std::optional<bool> poll(T &status)
        {
            Message command(status.opcode());
            Message response = request(command);
            if (!response.ok())
                return false;

            Message &cachedResponse = m_responseCache[command.opcode()];
            if (response == cachedResponse)
                return true;

            Parser fields(response);
            fields >> status;
            if (!check(fields))
                return false;

            cachedResponse = std::move(response);

            return std::nullopt;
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

} // namespace PegasusAstro