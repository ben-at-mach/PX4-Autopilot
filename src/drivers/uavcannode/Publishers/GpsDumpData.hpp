/****************************************************************************
 *
 *   Copyright (c) 2021 PX4 Development Team. All rights reserved.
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

#include "UavcanPublisherBase.hpp"
#include "UbxDumpFilter.hpp"
#include "../allocator.hpp"

#include <cstdlib>
#include <cstring>
#include <uavcan/equipment/gnss/GpsDump.hpp>
#include <uavcan/util/placement_new.hpp>

#include <drivers/drv_hrt.h>
#include <lib/drivers/device/Device.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/gps_dump.h>

namespace uavcannode
{

class GpsDumpPub :
	public UavcanPublisherBase,
	public uORB::SubscriptionCallbackWorkItem,
	private uavcan::Publisher<uavcan::equipment::gnss::GpsDump>
{
public:
	using Mode = UbxDumpFilter::Mode;

	GpsDumpPub(px4::WorkItem *work_item, uavcan::INode &node, const uavcan_node::Allocator &allocator,
		   Mode mode = Mode::Full, uint32_t selection = UbxDumpFilter::SelectRawx) :
		UavcanPublisherBase(uavcan::equipment::gnss::GpsDump::DefaultDataTypeID),
		uORB::SubscriptionCallbackWorkItem(work_item, ORB_ID(gps_dump)),
		uavcan::Publisher<uavcan::equipment::gnss::GpsDump>(node),
		_allocator(allocator),
		_mode(mode)
	{
		this->setPriority(uavcan::TransferPriority::NumericallyMax);

		if (_mode == Mode::Selected) {
			// Placement new avoids relying on nothrow overloads absent from
			// NuttX's minimal C++ library. Allocation failure affects export only.
			void *storage = malloc(sizeof(UbxDumpFilter));

			if (storage) {
				_filter = new (storage) UbxDumpFilter(selection,
								      uORB::SubscriptionCallbackWorkItem::get_last_generation());

			} else {
				PX4_ERR("Selected UBX export disabled: allocation failed");
			}
		}
	}

	~GpsDumpPub() override
	{
		uORB::SubscriptionCallbackWorkItem::unregisterCallback();

		if (_filter) {
			_filter->~UbxDumpFilter();
			free(_filter);
		}
	}

	void PrintInfo() override
	{
		if (uORB::SubscriptionCallbackWorkItem::advertised()) {
			printf("\t%s -> %s:%d\n",
			       uORB::SubscriptionCallbackWorkItem::get_topic()->o_name,
			       uavcan::equipment::gnss::GpsDump::getDataTypeFullName(),
			       id());
		}

		if (_mode == Mode::Full) {
			printf("\tGPS dump mode: full\n");

		} else if (_filter) {
			const uint32_t selection = _filter->selection();
			printf("\tGPS dump mode: filtered%s%s%s\n",
			       (selection & UbxDumpFilter::SelectRawx) ? " RAWX" : "",
			       (selection & UbxDumpFilter::SelectNavSig) ? " NAV-SIG" : "",
			       (selection & UbxDumpFilter::SelectMonRf) ? " MON-RF" : "");

		} else {
			printf("\tGPS dump mode: %s\n", _mode == Mode::Selected ? "disabled (allocation failed)" : "disabled");
		}
	}

	void BroadcastAnyUpdates() override
	{
		if (_mode == Mode::Full) {
			broadcastFull();

		} else if (_filter) {
			FilterIO io{*this};
			_filter->run(io, io, hrt_absolute_time());
			uORB::SubscriptionCallbackWorkItem::registerCallback();
		}
	}

private:
	struct FilterIO {
		GpsDumpPub &publisher;

		bool read(UbxDumpFilter::Input &input)
		{
			gps_dump_s dump{};

			if (!publisher.uORB::SubscriptionCallbackWorkItem::update(&dump)) {
				return false;
			}

			input.generation = publisher.uORB::SubscriptionCallbackWorkItem::get_last_generation();
			input.device_id = dump.device_id;
			input.instance = dump.instance;
			input.len = dump.len;
			union device::Device::DeviceId device_id;
			device_id.devid = dump.device_id;
			input.from_can = device_id.devid_s.bus_type == device::Device::DeviceBusType::DeviceBusType_UAVCAN;
			memcpy(input.data, dump.data, sizeof(input.data));
			return true;
		}

		bool hasRoom() const { return publisher.txQueueHasRoom(); }

		int send(const uint8_t *data, size_t length)
		{
			uavcan::equipment::gnss::GpsDump dump{};

			for (size_t i = 0; i < length; ++i) {
				dump.data.push_back(data[i]);
			}

			return publisher.uavcan::Publisher<uavcan::equipment::gnss::GpsDump>::broadcast(dump);
		}
	};

	void broadcastFull()
	{
		gps_dump_s gps_dump = {};

		unsigned last_generation = uORB::SubscriptionCallbackWorkItem::get_last_generation();
		bool updated = false;

		// Drain all available messages from the queue and publish to CAN.
		while (txQueueHasRoom() && (updated = uORB::SubscriptionCallbackWorkItem::update(&gps_dump))) {

			unsigned current_generation = uORB::SubscriptionCallbackWorkItem::get_last_generation();

			if (current_generation != last_generation + 1) {
				PX4_WARN("gps dump lost, generation %u -> %u", last_generation, current_generation);
			}

			last_generation = current_generation;

			// Don't rebroadcast data that we received over CAN. Without this, a node
			// configured with CANNODE_PUB_DUMP could echo peer broadcasts back
			// onto the bus, creating a CAN rebroadcast loop.
			// should never happen
			union device::Device::DeviceId device_id;
			device_id.devid = gps_dump.device_id;

			if (device_id.devid_s.bus_type == device::Device::DeviceBusType::DeviceBusType_UAVCAN) {
				continue;
			}

			// The high bit of len marks messages sent to the GPS. Only forward
			// messages received from the GPS.
			if (gps_dump.len & 0x80U) {
				continue;
			}

			const size_t data_length = gps_dump.len & 0x7FU;

			if (data_length > sizeof(gps_dump.data)) {
				PX4_WARN("invalid gps dump length %u", (unsigned)data_length);
				continue;
			}

			++_full_input_records;
			_full_input_bytes += data_length;
			uavcan::equipment::gnss::GpsDump dump = {};

			const size_t capacity = dump.data.capacity();
			size_t written = 0;
			int result = 0;

			while ((result >= 0) && written < data_length) {
				size_t chunk_size = data_length - written;

				if (chunk_size > capacity) {
					chunk_size = capacity;
				}

				for (size_t i = 0; i < chunk_size; i++) {
					dump.data.push_back(gps_dump.data[written]);
					written += 1;
				}

				result = uavcan::Publisher<uavcan::equipment::gnss::GpsDump>::broadcast(dump);

				if (result >= 0) {
					++_full_output_chunks;
					_full_output_bytes += chunk_size;
				}

				dump.data.clear();
			}
		}

		// ensure callback is registered
		uORB::SubscriptionCallbackWorkItem::registerCallback();
	}

	// Each queued CAN frame holds one block of the node's pool, and the TX queue is
	// capped at 126 frames. A 127-byte chunk is 19 frames.
	static constexpr uint16_t FramesPerChunk = 19;
	static constexpr uint16_t MaxPoolBlocksInUse = 60;

	bool txQueueHasRoom() const
	{
		return _allocator.getNumAllocatedBlocks() + FramesPerChunk <= MaxPoolBlocksInUse;
	}

	const uavcan_node::Allocator &_allocator;
	const Mode _mode;
	UbxDumpFilter *_filter{nullptr};
	uint64_t _full_input_records{0};
	uint64_t _full_input_bytes{0};
	uint64_t _full_output_chunks{0};
	uint64_t _full_output_bytes{0};
};
} // namespace uavcannode
