// license:BSD-3-Clause
// copyright-holders:keroism
/*
    Link between the packet radios of two systems, over UDP

    This stands in for the air between two systems that are emulated by
    separate instances of MAME. It carries whole packets without looking at
    them, so what is in them is up to the radio devices.

    It behaves like a radio would: a packet is sent once whether or not
    something is there to receive it, and one that arrives while the receiver is
    busy or switched off is lost. The two systems don't run in step, each does a
    frame's worth of work at a time, so a packet can take a few frames to arrive
    and an answer twice that.

    Each instance needs the address and port of the other one. To run both on
    the same computer:

    mame <system> -comm_localport 15112 -comm_remoteport 15113
    mame <system> -comm_localport 15113 -comm_remoteport 15112

    On different computers, each only needs the address of the other:

    mame <system> -comm_remotehost <address>

    There is no link with the default settings, as these have the instance as
    its own peer. Clearing either of the addresses also turns it off.
*/

#include "emu.h"
#include "radio_link.h"

#include "emuopts.h"

#include "asio.h"

#include <array>
#include <locale>
#include <optional>
#include <sstream>
#include <system_error>

//#define VERBOSE 1

#include "logmacro.h"


DEFINE_DEVICE_TYPE(RADIO_LINK, radio_link_device, "radio_link", "Packet radio link")


class radio_link_device::context
{
public:
	context(asio::ip::udp::endpoint const &local, asio::ip::udp::endpoint const &remote) :
		m_socket(m_ioctx),
		m_local(local),
		m_remote(remote)
	{
	}

	std::error_code start()
	{
		std::error_code err;
		m_socket.open(m_local.protocol(), err);
		if (!err)
			m_socket.bind(m_local, err);
		if (!err)
			m_socket.non_blocking(true, err);
		return err;
	}

	std::error_code send(u8 const *data, u32 length)
	{
		std::error_code err;
		m_socket.send_to(asio::buffer(data, length), m_remote, 0, err);
		return err;
	}

	// returns the length of the next packet from the other instance, or zero if
	// there is none
	std::size_t receive()
	{
		// others can send here as well, don't let them hold up the emulation
		for (unsigned tries = 0; tries < 16; tries++)
		{
			std::error_code err;
			asio::ip::udp::endpoint sender;
			std::size_t const length = m_socket.receive_from(asio::buffer(m_buffer), sender, 0, err);
			if (err == asio::error::would_block)
				return 0;
			if (!err && length && (sender == m_remote))
				return length;
		}
		return 0;
	}

	u8 const *data() const { return m_buffer.data(); }

private:
	asio::io_context m_ioctx;
	asio::ip::udp::socket m_socket;
	asio::ip::udp::endpoint const m_local;
	asio::ip::udp::endpoint const m_remote;
	std::array<u8, 2048> m_buffer;
};


namespace {

std::optional<asio::ip::udp::endpoint> parse_endpoint(char const *host, char const *port)
{
	std::error_code err;
	asio::ip::address const address = asio::ip::make_address(host, err);
	if (err)
		return std::nullopt;

	std::istringstream stream(port);
	stream.imbue(std::locale::classic());
	asio::ip::port_type number;
	if (!(stream >> number) || !number)
		return std::nullopt;

	return asio::ip::udp::endpoint(address, number);
}

} // anonymous namespace


radio_link_device::radio_link_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock) :
	device_t(mconfig, RADIO_LINK, tag, owner, clock),
	m_receive_cb(*this),
	m_poll_timer(nullptr)
{
}

radio_link_device::~radio_link_device()
{
}

void radio_link_device::device_start()
{
	m_receive_cb.resolve();
	m_poll_timer = timer_alloc(FUNC(radio_link_device::poll), this);

	open();
	start_polling();

	// what was sent in the meantime is long gone
	machine().add_notifier(MACHINE_NOTIFY_RESUME, machine_notify_delegate(&radio_link_device::discard, this));
}

void radio_link_device::device_stop()
{
	m_context.reset();
}

// the state may come from a session with a different setting
void radio_link_device::device_post_load()
{
	start_polling();
	discard();
}

void radio_link_device::open()
{
	emu_options const &options = mconfig().options();
	if (!*options.comm_localhost() || !*options.comm_remotehost())
		return;

	auto const local = parse_endpoint(options.comm_localhost(), options.comm_localport());
	if (!local)
	{
		osd_printf_error("[%s] invalid local address %s port %s, disabling the radio link.\n", tag(), options.comm_localhost(), options.comm_localport());
		return;
	}

	auto const remote = parse_endpoint(options.comm_remotehost(), options.comm_remoteport());
	if (!remote || (remote->protocol() != local->protocol()))
	{
		osd_printf_error("[%s] invalid remote address %s port %s, disabling the radio link.\n", tag(), options.comm_remotehost(), options.comm_remoteport());
		return;
	}

	if ((remote->port() == local->port()) && (remote->address().is_loopback() || (remote->address() == local->address())))
	{
		osd_printf_verbose("[%s] the remote address is this instance, there is no radio link.\n", tag());
		return;
	}

	auto ctx = std::make_unique<context>(*local, *remote);
	std::error_code const err = ctx->start();
	if (err)
	{
		osd_printf_error("[%s] error opening local address %s port %s, disabling the radio link (%s).\n", tag(), options.comm_localhost(), options.comm_localport(), err.message());
		return;
	}

	osd_printf_verbose("[%s] radio link to %s port %s.\n", tag(), options.comm_remotehost(), options.comm_remoteport());
	m_context = std::move(ctx);
}

void radio_link_device::start_polling()
{
	attotime const period = m_context ? attotime::from_msec(1) : attotime::never;
	m_poll_timer->adjust(period, 0, period);
}

void radio_link_device::send(u8 const *data, u32 length)
{
	if (!m_context)
		return;

	std::error_code const err = m_context->send(data, length);
	if (err)
		LOG("%s: error sending %u bytes: %s\n", machine().describe_context(), length, err.message());
	else
		LOG("%s: sent %u bytes\n", machine().describe_context(), length);
}

// Only takes one packet at a time. The other system sends all of its packets
// for a frame at once in real time, this puts some space between them again.
TIMER_CALLBACK_MEMBER(radio_link_device::poll)
{
	if (!m_context)
		return;

	std::size_t const length = m_context->receive();
	if (length)
	{
		LOG("%s: received %u bytes\n", machine().describe_context(), length);
		if (!m_receive_cb.isnull())
			m_receive_cb(m_context->data(), length);
	}
}

void radio_link_device::discard()
{
	if (m_context)
	{
		while (m_context->receive()) { }
	}
}
