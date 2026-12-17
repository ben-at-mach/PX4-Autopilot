/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#pragma once

#include <cstddef>
#include <cstdint>

namespace uavcannode
{

// No uORB/CAN dependencies: Source::read(Input &) and Sink::{hasRoom,send} are
// supplied by the publisher. Only selected frames occupy the bounded buffer.
class UbxDumpFilter
{
public:
	enum class Mode { Disabled, Full, Selected };
	enum Selection : uint32_t { SelectRawx = 1U, SelectNavSig = 2U, SelectMonRf = 4U };

	static constexpr size_t FrameCapacity = 8192;
	static constexpr size_t ChunkCapacity = 127;
	static constexpr size_t MaxInputBytes = 2048;
	static constexpr unsigned MaxInputRecords = 16;
	static constexpr unsigned MaxOutputChunks = 3;
	static constexpr uint64_t InputTimeoutUs = 2000000;
	static constexpr uint64_t OutputTimeoutUs = 1000000;

	static Mode modeFor(bool full, uint32_t selection)
	{
		return full ? Mode::Full : (selection ? Mode::Selected : Mode::Disabled);
	}

	struct Input {
		uint32_t generation{0};
		uint32_t device_id{0};
		uint8_t instance{0};
		uint8_t len{0};
		bool from_can{false};
		uint8_t data[ChunkCapacity] {};
	};

	struct Counters {
		uint64_t input_records{0};
		uint64_t input_bytes{0};
		uint64_t selected_frames{0};
		uint64_t selected_bytes{0};
		uint64_t other_frames{0};
		uint64_t output_chunks{0};
		uint64_t output_bytes{0};
		uint64_t complete_frames{0};
		uint64_t checksum_errors{0};
		uint64_t malformed_frames{0};
		uint64_t oversized_frames{0};
		uint64_t generation_gaps{0};
		uint64_t missing_records{0};
		uint64_t source_mismatches{0};
		uint64_t input_timeouts{0};
		uint64_t tx_errors{0};
		uint64_t output_timeouts{0};
		uint64_t partial_aborts{0};
	};

	explicit UbxDumpFilter(uint32_t selection, uint32_t last_generation) :
		_selection(selection),
		_last_generation(last_generation)
	{
		static_assert(24 + 32 * 255 <= FrameCapacity, "RAWX must fit without measurement truncation");
		static_assert(16 + 16 * 255 <= FrameCapacity, "NAV-SIG must fit without signal truncation");
		static_assert(12 + 24 * 255 <= FrameCapacity, "MON-RF must fit without block truncation");
	}

	UbxDumpFilter(const UbxDumpFilter &) = delete;
	UbxDumpFilter &operator=(const UbxDumpFilter &) = delete;

	const Counters &counters() const { return _counters; }

	uint32_t selection() const { return _selection; }

	bool sourceLatched() const { return _source_latched; }

	uint32_t sourceDeviceId() const { return _source_device_id; }

	uint8_t sourceInstance() const { return _source_instance; }

	size_t pendingBytes() const { return _ready ? _frame_size - _output_offset : 0; }

	uint64_t pendingAge(uint64_t now) const { return _ready ? now - _ready_since : 0; }

	template<typename Source, typename Sink>
	void run(Source &source, Sink &sink, uint64_t now)
	{
		if (!_ready && _state != State::Sync1 && now - _last_progress >= InputTimeoutUs) {
			++_counters.input_timeouts;
			resetParser();
		}

		size_t input_bytes = 0;
		unsigned input_records = 0;
		unsigned output_chunks = 0;

		while (true) {
			if (_ready) {
				if (now - _ready_since >= OutputTimeoutUs) {
					++_counters.output_timeouts;
					abortFrame();
					continue;
				}

				if (output_chunks >= MaxOutputChunks || !sink.hasRoom()) {
					break;
				}

				const size_t remaining = _frame_size - _output_offset;
				const size_t length = remaining < ChunkCapacity ? remaining : ChunkCapacity;
				const int result = sink.send(_frame + _output_offset, length);
				++output_chunks;

				if (result < 0) {
					++_counters.tx_errors;
					abortFrame();

				} else {
					++_counters.output_chunks;
					_counters.output_bytes += length;
					_output_offset += length;

					if (_output_offset == _frame_size) {
						++_counters.complete_frames;
						releaseFrame();
					}
				}

				continue;
			}

			if (input_bytes >= MaxInputBytes) {
				break;
			}

			if (_input_offset == _input_size) {
				if (input_records >= MaxInputRecords || !source.read(_input)) {
					break;
				}

				++input_records;
				_input_offset = 0;
				_input_size = 0;

				// All records advance the subscription generation, even TX or
				// foreign-source records that must not enter the parser.
				const uint32_t delta = _input.generation - _last_generation;

				if (delta != 1) {
					++_counters.generation_gaps;
					_counters.missing_records += delta > 1 ? delta - 1 : 0;
					resetParser();
				}

				_last_generation = _input.generation;
				const size_t length = _input.len & 0x7FU;

				if (_input.from_can || (_input.len & 0x80U) || length == 0 || length > sizeof(_input.data)) {
					continue;
				}

				if (!_source_latched) {
					_source_device_id = _input.device_id;
					_source_instance = _input.instance;
					_source_latched = true;
				}

				// PX4 device IDs encode bus type, bus and address in the low 16 bits.
				// The receiver model above them changes after startup detection.
				constexpr uint32_t physical_source_mask = 0xFFFFU;

				if ((_input.device_id & physical_source_mask) != (_source_device_id & physical_source_mask)
				    || _input.instance != _source_instance) {
					++_counters.source_mismatches;
					continue;
				}

				_source_device_id = _input.device_id;
				++_counters.input_records;
				_counters.input_bytes += length;
				_input_size = length;
			}

			while (_input_offset < _input_size && input_bytes < MaxInputBytes && !_ready) {
				parseByte(_input.data[_input_offset++], now);
				++input_bytes;
				_last_progress = now;
			}
		}
	}

private:
	enum class State { Sync1, Sync2, Class, ResyncClass, Id, LengthLow, LengthHigh, Payload, ChecksumA, ChecksumB };

	struct MessageLayout {
		uint32_t selection;
		uint8_t header_size;
		uint8_t block_size;
		uint8_t count_offset;
	};

	static MessageLayout messageLayout(uint8_t message_class, uint8_t message_id)
	{
		if (message_class == 0x02 && message_id == 0x15) {
			return {SelectRawx, 16, 32, 11};
		}

		if (message_class == 0x01 && message_id == 0x43) {
			return {SelectNavSig, 8, 16, 5};
		}

		if (message_class == 0x0A && message_id == 0x38) {
			return {SelectMonRf, 4, 24, 1};
		}

		return {};
	}

	void checksum(uint8_t byte)
	{
		_ck_a = static_cast<uint8_t>(_ck_a + byte);
		_ck_b = static_cast<uint8_t>(_ck_b + _ck_a);
	}

	bool selected(uint8_t message_class, uint8_t message_id) const
	{
		return (_selection & messageLayout(message_class, message_id).selection) != 0;
	}

	void resetParser()
	{
		_state = State::Sync1;
		_store = false;
	}

	void releaseFrame()
	{
		_ready = false;
		_frame_size = 0;
		_output_offset = 0;
		resetParser();
	}

	void abortFrame()
	{
		if (_output_offset > 0) {
			++_counters.partial_aborts;
		}

		releaseFrame();
	}

	void parseByte(uint8_t byte, uint64_t now)
	{
		switch (_state) {
		case State::Sync1:
			if (byte == 0xB5) {
				_state = State::Sync2;
			}

			break;

		case State::Sync2:
			if (byte == 0x62) {
				_ck_a = 0;
				_ck_b = 0;
				_state = State::Class;

			} else if (byte != 0xB5) {
				_state = State::Sync1;
			}

			break;

		case State::Class:
		case State::ResyncClass:

			// A bad checksum can itself equal the sync pair. Prefer a fresh
			// sync prefix over treating it as that candidate's message class.
			if (_state == State::ResyncClass && byte == 0xB5) {
				_state = State::Sync2;
				break;
			}

			_class = byte;
			checksum(byte);
			_state = State::Id;
			break;

		case State::Id:
			_id = byte;
			checksum(byte);
			_state = State::LengthLow;
			break;

		case State::LengthLow:
			_payload_length = byte;
			checksum(byte);
			_state = State::LengthHigh;
			break;

		case State::LengthHigh: {
				_payload_length |= static_cast<uint16_t>(byte) << 8;
				checksum(byte);
				_payload_read = 0;
				const auto layout = messageLayout(_class, _id);
				_store = (_selection & layout.selection) != 0;

				if (_store && _payload_length > FrameCapacity - 8) {
					++_counters.oversized_frames;
					_store = false;
				}

				if (_store && (_payload_length < layout.header_size
					       || (_payload_length - layout.header_size) % layout.block_size != 0
					       || _payload_length > layout.header_size + layout.block_size * 255)) {
					++_counters.malformed_frames;
					_store = false;
				}

				if (_store) {
					_frame[0] = 0xB5;
					_frame[1] = 0x62;
					_frame[2] = _class;
					_frame[3] = _id;
					_frame[4] = static_cast<uint8_t>(_payload_length);
					_frame[5] = byte;
				}

				_state = _payload_length == 0 ? State::ChecksumA : State::Payload;
				break;
			}

		case State::Payload:
			checksum(byte);

			if (_store) {
				_frame[6 + _payload_read] = byte;
			}

			if (++_payload_read == _payload_length) {
				_state = State::ChecksumA;
			}

			break;

		case State::ChecksumA:
			_received_ck_a = byte;

			if (_store) {
				_frame[6 + _payload_length] = byte;
			}

			_state = State::ChecksumB;
			break;

		case State::ChecksumB:
			if (_received_ck_a == _ck_a && byte == _ck_b) {
				if (_store) {
					const auto layout = messageLayout(_class, _id);

					if (_payload_length == layout.header_size + layout.block_size * _frame[6 + layout.count_offset]) {
						_frame[7 + _payload_length] = byte;
						_frame_size = _payload_length + 8;
						_output_offset = 0;
						_ready_since = now;
						_ready = true;
						++_counters.selected_frames;
						_counters.selected_bytes += _frame_size;

					} else {
						++_counters.malformed_frames;
					}

				} else if (!selected(_class, _id)) {
					++_counters.other_frames;
				}

				resetParser();

			} else {
				++_counters.checksum_errors;
				resetParser();

				if (_received_ck_a == 0xB5 && byte == 0x62) {
					_ck_a = 0;
					_ck_b = 0;
					_state = State::ResyncClass;

				} else if (byte == 0xB5) {
					_state = State::Sync2;
				}
			}

			break;
		}
	}

	const uint32_t _selection;
	uint32_t _last_generation;
	Counters _counters{};
	Input _input{};
	size_t _input_offset{0};
	size_t _input_size{0};
	uint32_t _source_device_id{0};
	uint8_t _source_instance{0};
	bool _source_latched{false};
	State _state{State::Sync1};
	uint8_t _class{0};
	uint8_t _id{0};
	uint8_t _ck_a{0};
	uint8_t _ck_b{0};
	uint8_t _received_ck_a{0};
	uint16_t _payload_length{0};
	uint16_t _payload_read{0};
	bool _store{false};
	uint64_t _last_progress{0};
	uint64_t _ready_since{0};
	size_t _frame_size{0};
	size_t _output_offset{0};
	bool _ready{false};
	uint8_t _frame[FrameCapacity] {};
};

} // namespace uavcannode
