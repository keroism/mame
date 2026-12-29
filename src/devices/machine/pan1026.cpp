// license:BSD-3-Clause
// copyright-holders:keroism
/*
    Panchip PAN1026 2.4GHz transceiver

    A packet radio in the style of the nRF24L01, compatible on air with
    Panchip's XN297L, that can also send and receive Bluetooth LE advertising
    packets. The SOP8 version has a 3-wire serial interface and no interrupt
    pin, the QFN16 version adds that pin and 4-wire serial. There is no chip
    enable pin on either, it is replaced by a pair of commands.

    The radio is emulated at the level of whole packets. They are handed to the
    air callback once they have been sent, together with the settings that have
    to be the same at both ends for them to be received, and packets from other
    radios come in through air_w. The preamble, scrambling and CRC are never
    seen by the host, so they only count for the time a packet takes.

    Things that differ from what the manual says or leaves open, from the way
    Panchip's own driver uses the chip:

    - A received payload is read in reverse: last byte first, with the bits in
      each byte swapped as well.
    - Sending starts as soon as there is a packet and the chip is enabled, it
      doesn't need the chip enable to be toggled.
    - Registers can be written whenever the 1.8V supply is up.
    - The commands unlocked by ACTIVATE always work, as the driver sends it an
      even number of times and still uses them.

    TODO:
    - I2C interface
    - the VCO calibration flag in FIFO_STATUS
    - EN_PA on the interrupt pin
    - An acknowledge has to arrive within a millisecond. That works between
      radios in the same machine, but not over a link to another one that isn't
      running in step.
*/

#include "emu.h"
#include "pan1026.h"

#include "hashing.h"
#include "multibyte.h"

#include <algorithm>

#define LOG_COMMANDS    (1U << 1)
#define LOG_RADIO       (1U << 2)

//#define VERBOSE (LOG_COMMANDS | LOG_RADIO)

#include "logmacro.h"


DEFINE_DEVICE_TYPE(PAN1026, pan1026_device, "pan1026", "Panchip PAN1026 2.4GHz Transceiver")


// sizes and reset values, lowest byte first as on the serial interface
pan1026_device::register_info const pan1026_device::s_registers[2][0x20] = {
	{
		{ 1, { 0x06 } },                                // 00 CONFIG
		{ 1, { 0x01 } },                                // 01 EN_AA
		{ 1, { 0xc1 } },                                // 02 AW_RXADDR
		{ 3, { 0x1e, 0x50, 0x5d } },                    // 03 SETUP_RX
		{ 1, { 0x03 } },                                // 04 SETUP_RETR
		{ 2, { 0x8e, 0x00 } },                          // 05 RF_CH
		{ 3, { 0x48, 0x2a, 0x49 } },                    // 06 SETUP_RXTX
		{ 1, { 0x0e } },                                // 07 STATUS
		{ 1, { 0x00 } },                                // 08 OBSERVE_TX
		{ 2, { 0x00, 0x80 } },                          // 09 DATAOUT
		{ 5, { 0xe7, 0xe7, 0xe7, 0xe7, 0xe7 } },        // 0a RX_ADDR_P0
		{ 5, { 0xc2, 0xc2, 0xc2, 0xc2, 0xc2 } },        // 0b RX_ADDR_P1
		{ 2, { 0xc4, 0xc3 } },                          // 0c RX_ADDR_P2P3
		{ 2, { 0xc6, 0xc5 } },                          // 0d RX_ADDR_P4P5
		{ 2, { 0xfb, 0x3f } },                          // 0e SETUP_RF
		{ 6, { 0x00, 0x41, 0x9c, 0xf7, 0xff, 0xff } },  // 0f AGC_TABLE
		{ 5, { 0xe7, 0xe7, 0xe7, 0xe7, 0xe7 } },        // 10 TX_ADDR
		{ 1, { 0x00 } },                                // 11 RX_PW_P0
		{ 1, { 0x80 } },                                // 12 RX_PW_P1
		{ 1, { 0x80 } },                                // 13 RX_PW_P2
		{ 1, { 0x00 } },                                // 14 RX_PW_P3
		{ 1, { 0x00 } },                                // 15 RX_PW_P4
		{ 1, { 0x00 } },                                // 16 RX_PW_P5
		{ 1, { 0x11 } },                                // 17 FIFO_STATUS
		{ 3, { 0xac, 0x60, 0x44 } },                    // 18 SETUP_PLL
		{ 1, { 0x0f } },                                // 19 DEMOD_CAL
		{ 3, { 0x00, 0xcc, 0xdf } },                    // 1a RF_CAL2
		{ 3, { 0x0b, 0xdf, 0x00 } },                    // 1b DEM_CAL2
		{ 1, { 0x00 } },                                // 1c DYNPD
		{ 1, { 0x00 } },                                // 1d FEATURE
		{ 2, { 0x68, 0x0e } },                          // 1e RF_CAL
		{ 5, { 0x0a, 0xa5, 0x0e, 0x60, 0x9c } }         // 1f BB_CAL
	},
	{
		{ 6, { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } },  // 00 WL_ADDR
		{ 1, { 0x00 } },                                // 01 WL_MATCH_MODE
		{ 4, { 0xd6, 0xbe, 0x89, 0x8e } },              // 02 ACCESS_ADDRESS
		{ 2, { 0x00, 0x00 } },                          // 03 DEV_COM_POS
		{ 2, { 0x00, 0x00 } },                          // 04 DEV_COM_NEG
		{ 1, { 0x35 } }                                 // 05 RX path
	}
};


pan1026_device::pan1026_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock) :
	device_t(mconfig, PAN1026, tag, owner, clock),
	m_data_cb(*this),
	m_irq_cb(*this),
	m_air_cb(*this)
{
}

void pan1026_device::device_start()
{
	m_air_cb.resolve();

	m_radio_timer = timer_alloc(FUNC(pan1026_device::radio_step), this);

	// the lines from the host belong to it, so they aren't changed by a reset
	m_csn = 1;
	m_sck = 0;
	m_data_in = 0;

	save_item(NAME(m_csn));
	save_item(NAME(m_sck));
	save_item(NAME(m_data_in));
	save_item(NAME(m_shift_in));
	save_item(NAME(m_shift_out));
	save_item(NAME(m_bit_count));
	save_item(NAME(m_byte_count));
	save_item(NAME(m_command));
	save_item(NAME(m_buffer));
	save_item(NAME(m_reg0));
	save_item(NAME(m_reg1));
	save_item(NAME(m_regs));
	save_item(NAME(m_page));
	save_item(NAME(m_flags));
	save_item(NAME(m_reset_hold));
	save_item(NAME(m_ce));
	save_item(STRUCT_MEMBER(m_tx_fifo.entry, data));
	save_item(STRUCT_MEMBER(m_tx_fifo.entry, length));
	save_item(STRUCT_MEMBER(m_tx_fifo.entry, type));
	save_item(NAME(m_tx_fifo.count));
	save_item(STRUCT_MEMBER(m_rx_fifo.entry, data));
	save_item(STRUCT_MEMBER(m_rx_fifo.entry, length));
	save_item(STRUCT_MEMBER(m_rx_fifo.entry, type));
	save_item(NAME(m_rx_fifo.count));
	save_item(NAME(m_state));
	save_item(NAME(m_sent.data));
	save_item(NAME(m_sent.length));
	save_item(NAME(m_sent.type));
	save_item(NAME(m_ack.data));
	save_item(NAME(m_ack.length));
	save_item(NAME(m_ack.type));
	save_item(NAME(m_sent_queued));
	save_item(NAME(m_tx_reuse));
	save_item(NAME(m_pid));
	save_item(NAME(m_ack_control));
	save_item(NAME(m_ack_address));
	save_item(NAME(m_ack_pipe));
	save_item(NAME(m_ack_repeat));
	save_item(NAME(m_last_valid));
	save_item(NAME(m_last_crc));
	save_item(NAME(m_frame));
	save_item(NAME(m_frame_length));
}

void pan1026_device::device_reset()
{
	m_shift_in = 0;
	m_shift_out = 0;
	m_bit_count = 0;
	m_byte_count = 0;
	m_command = CMD_NOP;
	std::fill(std::begin(m_buffer), std::end(m_buffer), 0);

	m_reg0 = 0x14;
	m_reg1 = 0x0d40;
	m_reset_hold = false;

	reset_core();
}


//**************************************************************************
//  SERIAL INTERFACE
//**************************************************************************

void pan1026_device::csn_w(int state)
{
	if (m_csn == (state ? 1 : 0))
		return;

	m_csn = state ? 1 : 0;
	if (m_csn)
	{
		if (m_byte_count)
			finish_command();
	}
	else
	{
		m_bit_count = 0;
		m_byte_count = 0;

		// MISO starts with the status in 4-wire mode
		m_shift_out = status_r();
		if (!BIT(m_reg1, 8))
			output_bit();
	}
}

void pan1026_device::sck_w(int state)
{
	if (m_sck == (state ? 1 : 0))
		return;

	m_sck = state ? 1 : 0;
	if (m_csn)
		return;

	if (m_sck)
	{
		m_shift_in = (m_shift_in << 1) | m_data_in;
		if (++m_bit_count == 8)
		{
			m_bit_count = 0;
			byte_w(m_shift_in);
		}
	}
	else if (!BIT(m_reg1, 8) || (m_byte_count && is_read(m_command)))
	{
		output_bit();
	}
}

void pan1026_device::output_bit()
{
	m_data_cb(BIT(m_shift_out, 7 - m_bit_count));
}

bool pan1026_device::is_read(u8 command)
{
	switch (command)
	{
	case CMD_R_RX_PL_WID:
	case CMD_R_RX_PAYLOAD:
	case CMD_R_3V_REG0:
	case CMD_R_3V_REG1:
	case CMD_R_PAGE:
		return true;
	default:
		return command < CMD_W_REGISTER;
	}
}

// a byte has been clocked in, prepare the one to clock out next
void pan1026_device::byte_w(u8 data)
{
	if (!m_byte_count)
		m_command = data;
	else if (!is_read(m_command) && (m_byte_count <= MAX_PAYLOAD))
		m_buffer[m_byte_count - 1] = data;

	if (m_byte_count < 0xff)
		m_byte_count++;

	m_shift_out = 0;
	if (is_read(m_command))
	{
		unsigned const offset = m_byte_count - 1;
		m_shift_out = byte_r(offset);
		if (offset < MAX_PAYLOAD)
			m_buffer[offset] = m_shift_out;
	}
}

u8 pan1026_device::byte_r(unsigned offset) const
{
	switch (m_command)
	{
	case CMD_R_3V_REG0:
		return offset ? 0 : m_reg0;
	case CMD_R_3V_REG1:
		return (offset < 2) ? (m_reg1 >> (offset * 8)) : 0;
	}

	if (!core_running())
		return 0;

	switch (m_command)
	{
	case CMD_R_RX_PL_WID:
		return m_rx_fifo.count ? m_rx_fifo.entry[0].length : 0;
	case CMD_R_RX_PAYLOAD:
		return (m_rx_fifo.count && (offset < m_rx_fifo.entry[0].length)) ? m_rx_fifo.entry[0].data[offset] : 0;
	case CMD_R_PAGE:
		return m_page;
	default:
		return register_r(m_command, offset);
	}
}

// commands take effect when the chip is deselected
void pan1026_device::finish_command()
{
	unsigned const length = std::min<unsigned>(m_byte_count - 1, MAX_PAYLOAD);

	if (VERBOSE & LOG_COMMANDS)
		log_command(length);

	// these are on the 3V side, and work without the 1.8V supply
	switch (m_command)
	{
	case CMD_W_3V_REG0:
		if (length)
			m_reg0 = m_buffer[0];
		break;

	case CMD_W_3V_REG1:
		if (length > 0)
			m_reg1 = (m_reg1 & 0xff00) | m_buffer[0];
		if (length > 1)
			m_reg1 = (m_reg1 & 0x00ff) | (u16(m_buffer[1]) << 8);
		break;

	case CMD_RST_SPI:
		if (length && (m_buffer[0] == 0x5a))
			m_reset_hold = true;
		else if (length && (m_buffer[0] == 0xa5))
			m_reset_hold = false;
		break;
	}

	if (!core_running())
	{
		reset_core();
		return;
	}

	if ((m_command >= CMD_W_REGISTER) && (m_command < CMD_W_REGISTER + 0x20))
	{
		for (unsigned i = 0; i < length; i++)
			register_w(m_command - CMD_W_REGISTER, i, m_buffer[i]);
	}
	else if ((m_command >= CMD_W_ACK_PAYLOAD) && (m_command < CMD_W_ACK_PAYLOAD + 6))
	{
		fifo_push(m_tx_fifo, m_command, m_buffer, length);
	}
	else switch (m_command)
	{
	case CMD_ACTIVATE:
		if (length && (m_buffer[0] == 0x8c))
			m_tx_reuse = false;
		break;

	case CMD_R_RX_PAYLOAD:
		if (length)
			fifo_remove(m_rx_fifo, 0);
		break;

	case CMD_W_TX_PAYLOAD:
	case CMD_W_TX_PAYLOAD_NOACK:
		m_tx_reuse = false;
		fifo_push(m_tx_fifo, m_command, m_buffer, length);
		break;

	case CMD_FLUSH_TX:
		m_tx_reuse = false;
		flush_tx();
		break;

	case CMD_FLUSH_RX:
		m_rx_fifo.count = 0;
		break;

	case CMD_REUSE_TX_PL:
		m_tx_reuse = m_sent.length != 0;
		break;

	case CMD_W_PAGE:
		if (length)
			m_page = BIT(m_buffer[0], 0);
		break;

	case CMD_CE_OFF:
		m_ce = false;
		break;

	case CMD_CE_ON:
		m_ce = true;
		break;

	case CMD_R_RX_PL_WID:
	case CMD_RST_SPI:
	case CMD_W_3V_REG0:
	case CMD_R_3V_REG0:
	case CMD_W_3V_REG1:
	case CMD_R_3V_REG1:
	case CMD_R_PAGE:
	case CMD_NOP:
		break;

	default:
		if (m_command >= CMD_W_REGISTER)
			logerror("%s: unknown command %02x\n", machine().describe_context(), m_command);
		break;
	}

	update_irq();
	update_radio();
}

// written as W command data, or R command = data
void pan1026_device::log_command(unsigned length)
{
	bool const read = is_read(m_command);
	std::string text = util::string_format("%c %02X", read ? 'R' : 'W', m_command);
	if (read)
		text += " =";
	for (unsigned i = 0; i < length; i++)
		text += util::string_format(" %02X", m_buffer[i]);
	LOGMASKED(LOG_COMMANDS, "%s: %s\n", machine().describe_context(), text);
}


//**************************************************************************
//  REGISTERS
//**************************************************************************

// everything on the 1.8V side
void pan1026_device::reset_core()
{
	for (unsigned page = 0; page < 2; page++)
		for (unsigned reg = 0; reg < 0x20; reg++)
			std::copy(std::begin(s_registers[page][reg].reset), std::end(s_registers[page][reg].reset), std::begin(m_regs[page][reg]));

	m_page = 0;
	m_flags = 0;
	m_ce = false;

	m_tx_fifo = fifo{};
	m_rx_fifo = fifo{};

	m_state = STATE_IDLE;
	m_sent = packet{};
	m_ack = packet{};
	m_sent_queued = false;
	m_tx_reuse = false;
	m_pid = 0;
	m_ack_control = 0;
	std::fill(std::begin(m_ack_address), std::end(m_ack_address), 0);
	m_ack_pipe = 0;
	m_ack_repeat = false;
	m_last_valid = false;
	m_last_crc = 0;
	std::fill(std::begin(m_frame), std::end(m_frame), 0);
	m_frame_length = 0;
	m_radio_timer->adjust(attotime::never);

	update_irq();
}

u8 pan1026_device::register_r(unsigned reg, unsigned offset) const
{
	if (offset >= s_registers[m_page][reg].width)
		return 0;

	if (!m_page && (reg == REG_STATUS))
		return status_r();
	else if (!m_page && (reg == REG_FIFO_STATUS))
		return fifo_status_r();
	else
		return m_regs[m_page][reg][offset];
}

void pan1026_device::register_w(unsigned reg, unsigned offset, u8 data)
{
	if (offset >= s_registers[m_page][reg].width)
		return;

	if (!m_page)
	{
		switch (reg)
		{
		case REG_STATUS:
			m_flags &= ~data;
			return;

		case REG_OBSERVE_TX:
		case REG_DATAOUT:
		case REG_FIFO_STATUS:
			return;

		case REG_RF_CH:
			m_regs[0][REG_OBSERVE_TX][0] &= 0x0f;
			break;

		case REG_RX_PW_P3:
			data &= 0x7f;
			break;
		}
	}

	m_regs[m_page][reg][offset] = data;
}

u8 pan1026_device::status_r() const
{
	u8 const pipe = m_rx_fifo.count ? m_rx_fifo.entry[0].type : 7;
	return m_flags | (pipe << 1) | ((m_tx_fifo.count >= fifo_limit()) ? 0x01 : 0x00);
}

u8 pan1026_device::fifo_status_r() const
{
	return
			(m_tx_reuse ? 0x40 : 0x00) |
			((m_tx_fifo.count >= fifo_limit()) ? 0x20 : 0x00) |
			(!m_tx_fifo.count ? 0x10 : 0x00) |
			((m_rx_fifo.count >= fifo_limit()) ? 0x02 : 0x00) |
			(!m_rx_fifo.count ? 0x01 : 0x00);
}

void pan1026_device::set_flags(u8 flags)
{
	m_flags |= flags;
	update_irq();
}

void pan1026_device::update_irq()
{
	// the mask bits are one below the flags
	bool const pending = (m_flags >> 1) & ~m_regs[0][REG_CONFIG][0];
	m_irq_cb((pending != bool(BIT(m_regs[0][REG_FEATURE][0], 7))) ? 0 : 1);
}


//**************************************************************************
//  PACKET BUFFERS
//**************************************************************************

// each direction has either two buffers of 32 bytes or one of 64
unsigned pan1026_device::payload_limit() const
{
	return (BIT(m_regs[0][REG_FEATURE][0], 3, 2) == 3) ? MAX_PAYLOAD : (MAX_PAYLOAD / 2);
}

unsigned pan1026_device::fifo_limit() const
{
	return MAX_PAYLOAD / payload_limit();
}

void pan1026_device::fifo_push(fifo &dest, u8 type, u8 const *data, unsigned length)
{
	if (!length || (dest.count >= fifo_limit()))
		return;

	packet &entry = dest.entry[dest.count++];
	entry = packet{};
	entry.type = type;
	entry.length = std::min(length, payload_limit());
	std::copy_n(data, entry.length, entry.data);
}

void pan1026_device::fifo_remove(fifo &src, unsigned index)
{
	if (index >= src.count)
		return;

	src.count--;
	for (unsigned i = index; i < src.count; i++)
		src.entry[i] = src.entry[i + 1];
}

void pan1026_device::flush_tx()
{
	m_tx_fifo.count = 0;
	m_sent_queued = false;
}

void pan1026_device::push_received(unsigned pipe, u8 const *data, unsigned length)
{
	u8 reversed[MAX_PAYLOAD];
	for (unsigned i = 0; i < length; i++)
		reversed[i] = bitswap<8>(data[length - 1 - i], 0, 1, 2, 3, 4, 5, 6, 7);
	fifo_push(m_rx_fifo, pipe, reversed, length);
}


//**************************************************************************
//  RADIO
//**************************************************************************

bool pan1026_device::dynamic_length(unsigned pipe) const
{
	return
			BIT(m_regs[0][REG_FEATURE][0], 2) &&
			BIT(m_regs[0][REG_DYNPD][0], pipe) &&
			BIT(m_regs[0][REG_EN_AA][0], pipe);
}

unsigned pan1026_device::address_width() const
{
	return ble_mode() ? 4 : (2 + BIT(m_regs[0][REG_AW_RXADDR][0], 6, 2));
}

void pan1026_device::pipe_address(unsigned pipe, u8 *dest) const
{
	std::fill_n(dest, 5, 0);
	if (ble_mode())
	{
		std::copy_n(m_regs[1][REG_ACCESS_ADDR], 4, dest);
		return;
	}

	std::copy_n(m_regs[0][pipe ? REG_RX_ADDR_P1 : REG_RX_ADDR_P0], address_width(), dest);

	// pipes 2 to 5 have a lowest byte of their own, with the higher pipe of a
	// pair in the lower byte of the register
	if (pipe >= 2)
		dest[0] = m_regs[0][REG_RX_ADDR_P2P3 + BIT(pipe - 2, 1)][BIT(~pipe, 0)];
}

// what the receiver has to have set the same way as the transmitter
void pan1026_device::air_format(u8 *dest) const
{
	u8 const config = m_regs[0][REG_CONFIG][0];

	dest[0] = 'P';
	dest[1] = '2';
	dest[2] = '4';
	dest[3] = 1; // version of the layout
	put_u16be(&dest[4], 2336 + m_regs[0][REG_RF_CH][0]);
	dest[6] =
			BIT(m_regs[0][REG_EN_AA][0], 6, 2) |        // data rate
			(BIT(config, 6, 2) << 2) |                  // mode
			((BIT(config, 1) ? BIT(config, 1, 2) : 0) << 4) | // CRC
			(BIT(m_regs[0][REG_DEMOD_CAL][0], 0) << 6); // scrambling
	dest[7] = address_width();
}

void pan1026_device::build_frame(u8 const *address, u8 control, packet const &payload)
{
	air_format(&m_frame[AIR_FORMAT]);
	m_frame[AIR_CONTROL] = control;
	std::copy_n(address, 5, &m_frame[AIR_ADDRESS]);
	m_frame[AIR_LENGTH] = payload.length;
	std::copy_n(payload.data, payload.length, &m_frame[AIR_PAYLOAD]);
	m_frame_length = AIR_PAYLOAD + payload.length;
}

// from the start of an operation to the first bit on air
attotime pan1026_device::lead_in_time() const
{
	u32 const timing = get_u32le(m_regs[0][REG_BB_CAL]);
	unsigned const us =
			(BIT(timing, 30, 2) * 4) +
			(BIT(timing, 27, 3) * 8) +
			(std::max(BIT(timing, 17, 6), BIT(timing, 11, 6)) * 16) +
			(BIT(timing, 23, 4) * 8);
	return attotime::from_ticks(us * 16, clock());
}

attotime pan1026_device::frame_time() const
{
	unsigned bits;
	if (ble_mode())
	{
		bits = 8 * (1 + 4 + m_frame[AIR_LENGTH] + 3);
	}
	else
	{
		u8 const config = m_regs[0][REG_CONFIG][0];
		unsigned const crc = BIT(config, 1) ? (1 + BIT(config, 2)) : 0;
		bits = 8 * (3 + address_width() + m_frame[AIR_LENGTH] + crc);
		if (m_frame[AIR_CONTROL] & CONTROL_ENHANCED)
			bits += 10;
	}

	// 1Mbps, 2Mbps or 250kbps
	static constexpr unsigned CLOCKS_PER_BIT[4] = { 16, 8, 16, 64 };
	return attotime::from_ticks(bits * CLOCKS_PER_BIT[BIT(m_regs[0][REG_EN_AA][0], 6, 2)], clock());
}

attotime pan1026_device::ack_timeout() const
{
	static constexpr unsigned ACK_UNIT[4] = { 32, 16, 32, 128 };

	u32 const timing = get_u32le(m_regs[0][REG_BB_CAL]);
	unsigned const us = (BIT(timing, 6, 5) * 16) + (BIT(timing, 0, 6) * ACK_UNIT[BIT(m_regs[0][REG_EN_AA][0], 6, 2)]);
	return attotime::from_ticks(us * 16, clock());
}

// see if there is something to send
void pan1026_device::update_radio()
{
	if (!radio_powered())
	{
		m_state = STATE_IDLE;
		m_radio_timer->adjust(attotime::never);
		return;
	}

	if ((m_state != STATE_IDLE) || !m_ce || BIT(m_regs[0][REG_CONFIG][0], 0))
		return;

	if (!m_tx_fifo.count && !m_tx_reuse)
		return;

	// giving up on a packet always has to be acknowledged by the host, the
	// other flags only if it asks for that
	if ((m_flags & FLAG_MAX_RT) || (m_flags && BIT(m_regs[0][REG_DYNPD][0], 6)))
		return;

	m_regs[0][REG_OBSERVE_TX][0] &= 0xf0;
	if (m_tx_fifo.count && !m_sent_queued)
	{
		m_sent = m_tx_fifo.entry[0];
		m_sent_queued = true;
		m_pid = (m_pid + 1) & CONTROL_PID;
	}
	start_transmit();
}

void pan1026_device::start_transmit()
{
	bool const enhanced =
			!ble_mode() &&
			BIT(m_regs[0][REG_EN_AA][0], 0) &&
			BIT(m_regs[0][REG_SETUP_RETR][0], 0, 4);

	u8 control = 0;
	if (enhanced)
	{
		control = CONTROL_ENHANCED | m_pid;
		if (m_sent.type == CMD_W_TX_PAYLOAD_NOACK)
			control |= CONTROL_NO_ACK;
	}

	u8 address[5] = { 0, 0, 0, 0, 0 };
	if (ble_mode())
		std::copy_n(m_regs[1][REG_ACCESS_ADDR], 4, address);
	else
		std::copy_n(m_regs[0][REG_TX_ADDR], address_width(), address);

	build_frame(address, control, m_sent);
	m_state = STATE_SENDING;
	m_radio_timer->adjust(lead_in_time() + frame_time());
}

void pan1026_device::transmit_done()
{
	if (m_sent_queued)
		fifo_remove(m_tx_fifo, 0);
	m_sent_queued = false;

	m_state = STATE_IDLE;
	set_flags(FLAG_TX_DS);
	update_radio();
}

// the packet is left in the FIFO
void pan1026_device::transmit_failed()
{
	u8 &observe = m_regs[0][REG_OBSERVE_TX][0];
	if (observe < 0xf0)
		observe += 0x10;

	LOGMASKED(LOG_RADIO, "%s: no ACK\n", machine().describe_context());
	m_state = STATE_IDLE;
	set_flags(FLAG_MAX_RT);
}

TIMER_CALLBACK_MEMBER(pan1026_device::radio_step)
{
	switch (m_state)
	{
	case STATE_SENDING:
	case STATE_ACK_SENDING:
	{
		bool const wait = (m_state == STATE_SENDING) && ((m_frame[AIR_CONTROL] & (CONTROL_ENHANCED | CONTROL_NO_ACK)) == CONTROL_ENHANCED);
		bool const done = (m_state == STATE_SENDING) && !wait;
		m_state = wait ? STATE_WAIT_ACK : STATE_IDLE;
		if (wait)
			m_radio_timer->adjust(ack_timeout());

		LOGMASKED(LOG_RADIO, "%s: sent %u bytes on %u MHz\n", machine().describe_context(), m_frame[AIR_LENGTH], get_u16be(&m_frame[4]));
		if (!m_air_cb.isnull())
			m_air_cb(m_frame, m_frame_length);

		if (done)
			transmit_done();
		else if (!wait)
			update_radio();
		break;
	}

	case STATE_WAIT_ACK:
		// the setting is the number of times to send it in total
		if ((BIT(m_regs[0][REG_OBSERVE_TX][0], 0, 4) + 1) < BIT(m_regs[0][REG_SETUP_RETR][0], 0, 4))
		{
			m_state = STATE_RETRY;
			m_radio_timer->adjust(attotime::from_ticks((BIT(m_regs[0][REG_SETUP_RETR][0], 4, 4) + 1) * 250 * 16, clock()));
		}
		else
		{
			transmit_failed();
		}
		break;

	case STATE_RETRY:
		m_regs[0][REG_OBSERVE_TX][0]++;
		start_transmit();
		break;

	case STATE_ACK_SETUP:
		start_ack();
		break;
	}
}

// a packet sent by another radio
void pan1026_device::air_w(u8 const *data, u32 length)
{
	if ((length < AIR_PAYLOAD) || (data[AIR_LENGTH] > MAX_PAYLOAD) || (length != (AIR_PAYLOAD + data[AIR_LENGTH])))
		return;

	if (!m_ce || !radio_powered())
		return;

	u8 format[AIR_CONTROL];
	air_format(format);
	if (!std::equal(std::begin(format), std::end(format), &data[AIR_FORMAT]))
		return;

	if (data[AIR_CONTROL] & CONTROL_IS_ACK)
		receive_ack(data);
	else
		receive_packet(data);
}

void pan1026_device::receive_ack(u8 const *data)
{
	u8 address[5];
	pipe_address(0, address);
	if ((m_state != STATE_WAIT_ACK) ||
			((data[AIR_CONTROL] & CONTROL_PID) != m_pid) ||
			!std::equal(std::begin(address), std::end(address), &data[AIR_ADDRESS]))
		return;

	LOGMASKED(LOG_RADIO, "%s: received ACK with %u bytes\n", machine().describe_context(), data[AIR_LENGTH]);
	m_radio_timer->adjust(attotime::never);
	if (data[AIR_LENGTH] && (m_rx_fifo.count < fifo_limit()))
	{
		push_received(0, &data[AIR_PAYLOAD], data[AIR_LENGTH]);
		set_flags(FLAG_RX_DR);
	}
	transmit_done();
}

void pan1026_device::receive_packet(u8 const *data)
{
	if ((m_state != STATE_IDLE) || !BIT(m_regs[0][REG_CONFIG][0], 0))
		return;

	if (m_flags && BIT(m_regs[0][REG_DYNPD][0], 6))
		return;

	unsigned pipe;
	for (pipe = 0; pipe < 6; pipe++)
	{
		u8 address[5];
		pipe_address(pipe, address);
		if (BIT(m_regs[0][REG_AW_RXADDR][0], pipe) && std::equal(std::begin(address), std::end(address), &data[AIR_ADDRESS]))
			break;
	}
	if (pipe >= 6)
		return;

	unsigned const length = data[AIR_LENGTH];
	bool const enhanced = data[AIR_CONTROL] & CONTROL_ENHANCED;
	if (!length || (length > payload_limit()))
		return;

	if (ble_mode())
	{
		if (!ble_filter(data))
			return;
	}
	else
	{
		if (enhanced != bool(BIT(m_regs[0][REG_EN_AA][0], pipe)))
			return;
		if (!dynamic_length(pipe) && (length != (m_regs[0][REG_RX_PW_P0 + pipe][0] & 0x7f)))
			return;
	}

	// a packet that is sent again because the ACK got lost is only answered
	bool repeat = false;
	if (enhanced)
	{
		u32 const crc = util::crc32_creator::simple(&data[AIR_CONTROL], AIR_PAYLOAD - AIR_CONTROL + length);
		repeat = m_last_valid && (m_last_crc == crc);
		m_last_crc = crc;
	}

	if (!repeat)
	{
		if (m_rx_fifo.count >= fifo_limit())
		{
			// it wasn't taken, so it has to be new when it comes again
			m_last_valid = false;
			return;
		}

		LOGMASKED(LOG_RADIO, "%s: received %u bytes on pipe %u\n", machine().describe_context(), length, pipe);
		push_received(pipe, &data[AIR_PAYLOAD], length);
		m_last_valid = enhanced;
		set_flags(FLAG_RX_DR);
	}

	if (enhanced && !(data[AIR_CONTROL] & CONTROL_NO_ACK))
	{
		m_state = STATE_ACK_SETUP;
		m_ack_control = CONTROL_ENHANCED | CONTROL_IS_ACK | (data[AIR_CONTROL] & CONTROL_PID);
		std::copy_n(&data[AIR_ADDRESS], 5, m_ack_address);
		m_ack_pipe = pipe;
		m_ack_repeat = repeat;
		m_radio_timer->adjust(lead_in_time());
	}
}

// looks at the last two bytes of the first eight in AdvD, which follows the
// two byte header and six byte address
bool pan1026_device::ble_filter(u8 const *data) const
{
	unsigned const length = data[AIR_LENGTH];
	u8 const *const payload = &data[AIR_PAYLOAD];
	u8 const *const match = m_regs[1][REG_WL_ADDR];

	switch (BIT(m_regs[1][REG_WL_MODE][0], 0, 3))
	{
	case 1:
		return (length > 14) && (payload[14] == match[5]);
	case 2:
		return (length > 14) && (payload[14] == match[5]) && (payload[13] == match[4]);
	default:
		return true;
	}
}

// The payload is picked up at the last moment, which leaves the host the time
// from the interrupt until now to write one.
void pan1026_device::start_ack()
{
	if (!m_ack_repeat)
	{
		m_ack = packet{};
		if (BIT(m_regs[0][REG_FEATURE][0], 1) && dynamic_length(m_ack_pipe))
		{
			for (unsigned i = 0; i < m_tx_fifo.count; i++)
			{
				if (m_tx_fifo.entry[i].type == (CMD_W_ACK_PAYLOAD + m_ack_pipe))
				{
					m_ack = m_tx_fifo.entry[i];
					fifo_remove(m_tx_fifo, i);
					break;
				}
			}
		}
	}

	build_frame(m_ack_address, m_ack_control, m_ack);
	m_state = STATE_ACK_SENDING;
	m_radio_timer->adjust(frame_time());
}
