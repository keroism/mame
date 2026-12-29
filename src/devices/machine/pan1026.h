// license:BSD-3-Clause
// copyright-holders:keroism
#ifndef MAME_MACHINE_PAN1026_H
#define MAME_MACHINE_PAN1026_H

#pragma once


class pan1026_device : public device_t
{
public:
	using air_delegate = device_delegate<void (u8 const *data, u32 length)>;

	pan1026_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 16'000'000);

	// serial interface; data is a single bidirectional line in 3-wire mode, or
	// MOSI and MISO in 4-wire mode
	auto data_cb() { return m_data_cb.bind(); }
	void csn_w(int state);
	void sck_w(int state);
	void data_w(int state) { m_data_in = state ? 1 : 0; }

	auto irq_cb() { return m_irq_cb.bind(); }

	// whole packets, in place of the radio waves
	template <typename... T> void set_air_callback(T &&... args) { m_air_cb.set(std::forward<T>(args)...); }
	void air_w(u8 const *data, u32 length);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	static constexpr unsigned MAX_PAYLOAD = 64;
	static constexpr unsigned FIFO_DEPTH = 2;

	// layout of a packet on its way to another radio
	static constexpr unsigned AIR_FORMAT = 0;       // everything that has to be the same on both sides
	static constexpr unsigned AIR_CONTROL = 8;
	static constexpr unsigned AIR_ADDRESS = 9;
	static constexpr unsigned AIR_LENGTH = 14;
	static constexpr unsigned AIR_PAYLOAD = 15;
	static constexpr unsigned AIR_MAX = AIR_PAYLOAD + MAX_PAYLOAD;

	enum : u8
	{
		STATE_IDLE,
		STATE_SENDING,
		STATE_WAIT_ACK,
		STATE_RETRY,
		STATE_ACK_SETUP,
		STATE_ACK_SENDING
	};

	struct packet
	{
		u8 data[MAX_PAYLOAD];
		u8 length;
		u8 type;                // command that wrote it, or the pipe it was received on
	};

	struct fifo
	{
		packet entry[FIFO_DEPTH];
		u8 count;
	};

	struct register_info
	{
		u8 width;
		u8 reset[6];
	};

	static register_info const s_registers[2][0x20];

	TIMER_CALLBACK_MEMBER(radio_step);

	// serial interface
	static bool is_read(u8 command);
	void byte_w(u8 data);
	u8 byte_r(unsigned offset) const;
	void output_bit();
	void finish_command();
	void log_command(unsigned length);

	// registers
	bool core_running() const { return BIT(m_reg0, 0) && BIT(m_reg1, 1) && !m_reset_hold; }
	bool radio_powered() const { return core_running() && (BIT(m_reg1, 0, 4) == 0xf); }
	void reset_core();
	u8 register_r(unsigned reg, unsigned offset) const;
	void register_w(unsigned reg, unsigned offset, u8 data);
	u8 status_r() const;
	u8 fifo_status_r() const;
	void set_flags(u8 flags);
	void update_irq();

	// packet buffers
	unsigned payload_limit() const;
	unsigned fifo_limit() const;
	void fifo_push(fifo &dest, u8 type, u8 const *data, unsigned length);
	void fifo_remove(fifo &src, unsigned index);
	void flush_tx();
	void push_received(unsigned pipe, u8 const *data, unsigned length);

	// radio
	bool ble_mode() const { return BIT(m_regs[0][REG_CONFIG][0], 6, 2) == 1; }
	bool dynamic_length(unsigned pipe) const;
	unsigned address_width() const;
	void pipe_address(unsigned pipe, u8 *dest) const;
	void air_format(u8 *dest) const;
	void build_frame(u8 const *address, u8 control, packet const &payload);
	attotime lead_in_time() const;
	attotime frame_time() const;
	attotime ack_timeout() const;
	void update_radio();
	void start_transmit();
	void transmit_done();
	void transmit_failed();
	void receive_ack(u8 const *data);
	void receive_packet(u8 const *data);
	bool ble_filter(u8 const *data) const;
	void start_ack();

	devcb_write_line m_data_cb;
	devcb_write_line m_irq_cb;
	air_delegate m_air_cb;

	emu_timer *m_radio_timer;

	// serial interface
	u8 m_csn;
	u8 m_sck;
	u8 m_data_in;
	u8 m_shift_in;
	u8 m_shift_out;
	u8 m_bit_count;
	u8 m_byte_count;
	u8 m_command;
	u8 m_buffer[MAX_PAYLOAD];

	// registers that keep their value in deep sleep
	u8 m_reg0;
	u16 m_reg1;

	u8 m_regs[2][0x20][6];
	u8 m_page;
	u8 m_flags;                 // RX_DR, TX_DS and MAX_RT, as in the status register
	bool m_reset_hold;
	bool m_ce;

	fifo m_tx_fifo;
	fifo m_rx_fifo;

	u8 m_state;
	packet m_sent;              // the last packet sent
	packet m_ack;               // the last ACK payload sent
	bool m_sent_queued;         // m_sent is still the head of the FIFO
	bool m_tx_reuse;
	u8 m_pid;
	u8 m_ack_control;
	u8 m_ack_address[5];
	u8 m_ack_pipe;
	bool m_ack_repeat;
	bool m_last_valid;
	u32 m_last_crc;             // identifies the last packet received with auto-ACK
	u8 m_frame[AIR_MAX];
	u8 m_frame_length;

	static constexpr u8 CMD_R_REGISTER          = 0x00;
	static constexpr u8 CMD_W_REGISTER          = 0x20;
	static constexpr u8 CMD_ACTIVATE            = 0x50;
	static constexpr u8 CMD_RST_SPI             = 0x53;
	static constexpr u8 CMD_R_RX_PL_WID         = 0x60;
	static constexpr u8 CMD_R_RX_PAYLOAD        = 0x61;
	static constexpr u8 CMD_W_TX_PAYLOAD        = 0xa0;
	static constexpr u8 CMD_W_ACK_PAYLOAD       = 0xa8;
	static constexpr u8 CMD_W_TX_PAYLOAD_NOACK  = 0xb0;
	static constexpr u8 CMD_FLUSH_TX            = 0xe1;
	static constexpr u8 CMD_FLUSH_RX            = 0xe2;
	static constexpr u8 CMD_REUSE_TX_PL         = 0xe3;
	static constexpr u8 CMD_W_PAGE              = 0xf0;
	static constexpr u8 CMD_W_3V_REG0           = 0xf1;
	static constexpr u8 CMD_R_3V_REG0           = 0xf2;
	static constexpr u8 CMD_W_3V_REG1           = 0xf3;
	static constexpr u8 CMD_R_3V_REG1           = 0xf4;
	static constexpr u8 CMD_CE_OFF              = 0xfc;
	static constexpr u8 CMD_CE_ON               = 0xfd;
	static constexpr u8 CMD_R_PAGE              = 0xfe;
	static constexpr u8 CMD_NOP                 = 0xff;

	// page 0
	static constexpr unsigned REG_CONFIG        = 0x00;
	static constexpr unsigned REG_EN_AA         = 0x01;
	static constexpr unsigned REG_AW_RXADDR     = 0x02;
	static constexpr unsigned REG_SETUP_RETR    = 0x04;
	static constexpr unsigned REG_RF_CH         = 0x05;
	static constexpr unsigned REG_STATUS        = 0x07;
	static constexpr unsigned REG_OBSERVE_TX    = 0x08;
	static constexpr unsigned REG_DATAOUT       = 0x09;
	static constexpr unsigned REG_RX_ADDR_P0    = 0x0a;
	static constexpr unsigned REG_RX_ADDR_P1    = 0x0b;
	static constexpr unsigned REG_RX_ADDR_P2P3  = 0x0c;
	static constexpr unsigned REG_TX_ADDR       = 0x10;
	static constexpr unsigned REG_RX_PW_P0      = 0x11;
	static constexpr unsigned REG_RX_PW_P3      = 0x14;
	static constexpr unsigned REG_FIFO_STATUS   = 0x17;
	static constexpr unsigned REG_DEMOD_CAL     = 0x19;
	static constexpr unsigned REG_DYNPD         = 0x1c;
	static constexpr unsigned REG_FEATURE       = 0x1d;
	static constexpr unsigned REG_BB_CAL        = 0x1f;

	// page 1
	static constexpr unsigned REG_WL_ADDR       = 0x00;
	static constexpr unsigned REG_WL_MODE       = 0x01;
	static constexpr unsigned REG_ACCESS_ADDR   = 0x02;

	static constexpr u8 FLAG_RX_DR              = 0x40;
	static constexpr u8 FLAG_TX_DS              = 0x20;
	static constexpr u8 FLAG_MAX_RT             = 0x10;
	static constexpr u8 FLAG_ALL                = 0x70;

	static constexpr u8 CONTROL_PID             = 0x03;
	static constexpr u8 CONTROL_NO_ACK          = 0x04;
	static constexpr u8 CONTROL_IS_ACK          = 0x08;
	static constexpr u8 CONTROL_ENHANCED        = 0x10;
};

DECLARE_DEVICE_TYPE(PAN1026, pan1026_device)

#endif // MAME_MACHINE_PAN1026_H
