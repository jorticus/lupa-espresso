#pragma once

#include <IPAddress.h>
#include <lwip/dns.h>
#include <lwip/tcpip.h>
#include <freertos/FreeRTOS.h>
#include <cstdio>

namespace AsyncDns {

enum class State : uint8_t {
    Pending,
    Success,
    Failure,
};

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static char s_hostname[256] = {0};
static uint32_t s_generation = 0;
static uint32_t s_activeGeneration = 0;
static uint32_t s_doneGeneration = 0;
static bool s_pending = false;
static State s_doneState = State::Failure;
static IPAddress s_doneAddress;

static uint32_t nextGeneration()
{
    ++s_generation;
    if (s_generation == 0) {
        ++s_generation;
    }
    return s_generation;
}

static void completeLookup(uint32_t generation, State state, const IPAddress& address)
{
    portENTER_CRITICAL(&s_mux);
    if (generation == s_activeGeneration) {
        s_doneGeneration = generation;
        s_doneState = state;
        s_doneAddress = address;
        s_pending = false;
    }
    portEXIT_CRITICAL(&s_mux);
}

static void dnsFoundCallback(const char* name, const ip_addr_t* ipaddr, void* callbackArg)
{
    (void)name;
    const uint32_t generation = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(callbackArg));

    if (ipaddr) {
        completeLookup(generation, State::Success, IPAddress(ipaddr));
    } else {
        completeLookup(generation, State::Failure, IPAddress(static_cast<uint32_t>(0)));
    }
}

static void startLookupOnTcpipThread(void* callbackArg)
{
    const uint32_t generation = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(callbackArg));
    ip_addr_t address;

    err_t err = dns_gethostbyname_addrtype(
        s_hostname,
        &address,
        dnsFoundCallback,
        callbackArg,
        LWIP_DNS_ADDRTYPE_IPV4_IPV6);

    if (err == ERR_OK) {
        completeLookup(generation, State::Success, IPAddress(&address));
    } else if (err != ERR_INPROGRESS) {
        completeLookup(generation, State::Failure, IPAddress(static_cast<uint32_t>(0)));
    }
}

/// @brief Start a single in-flight DNS lookup without blocking the caller.
/// @param hostname Literal IP address or hostname to resolve.
/// @return Nonzero generation ID, or zero if a lookup is already in progress or scheduling failed.
static uint32_t start(const char* hostname)
{
    if (!hostname || hostname[0] == '\0') {
        return 0;
    }

    portENTER_CRITICAL(&s_mux);
    if (s_pending) {
        portEXIT_CRITICAL(&s_mux);
        return 0;
    }
    portEXIT_CRITICAL(&s_mux);

    IPAddress literal;
    if (literal.fromString(hostname)) {
        portENTER_CRITICAL(&s_mux);
        const uint32_t generation = nextGeneration();
        s_doneGeneration = generation;
        s_doneState = State::Success;
        s_doneAddress = literal;
        portEXIT_CRITICAL(&s_mux);
        return generation;
    }

    portENTER_CRITICAL(&s_mux);
    if (s_pending) {
        portEXIT_CRITICAL(&s_mux);
        return 0;
    }

    const uint32_t generation = nextGeneration();
    s_activeGeneration = generation;
    s_pending = true;
    snprintf(s_hostname, sizeof(s_hostname), "%s", hostname);
    portEXIT_CRITICAL(&s_mux);

    void* callbackArg = reinterpret_cast<void*>(static_cast<uintptr_t>(generation));
    if (tcpip_try_callback(startLookupOnTcpipThread, callbackArg) != ERR_OK) {
        completeLookup(generation, State::Failure, IPAddress(static_cast<uint32_t>(0)));
        return 0;
    }

    return generation;
}

/// @brief Poll a started lookup.
/// @param generation Lookup generation returned by start().
/// @param address Receives the resolved address on success.
/// @return Current state; stale generations remain pending until they no longer match.
static State poll(uint32_t generation, IPAddress& address)
{
    portENTER_CRITICAL(&s_mux);
    if (s_doneGeneration == generation && !s_pending) {
        const State state = s_doneState;
        address = s_doneAddress;
        portEXIT_CRITICAL(&s_mux);
        return state;
    }
    portEXIT_CRITICAL(&s_mux);
    return State::Pending;
}

static bool isPending()
{
    portENTER_CRITICAL(&s_mux);
    const bool pending = s_pending;
    portEXIT_CRITICAL(&s_mux);
    return pending;
}

} // namespace AsyncDns
