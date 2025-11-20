// Copyright 2025 Enactic, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <linux/can.h>
#include <linux/can/raw.h>

#include <iostream>
#include <openarm/can/socket/arm_component.hpp>

namespace openarm::can::socket {

/**
 * @brief コンストラクタ
 * @param can_socket このコンポーネントが利用する CAN ソケット
 *
 * 親クラスである `damiao_motor::DMDeviceCollection` を初期化する。
 */
ArmComponent::ArmComponent(canbus::CANSocket& can_socket)
    : damiao_motor::DMDeviceCollection(can_socket) {}

/**
 * @brief 複数のモータデバイスを初期化して登録する
 * @param motor_types モータ種別の配列
 * @param send_can_ids 各モータの送信 CAN ID の配列
 * @param recv_can_ids 各モータの受信 CAN ID の配列
 * @param use_fd CAN FD を使用する場合は true
 *
 * 内部で `damiao_motor::Motor` を確保し、それに紐づく `DMCANDevice` を生成して
 * デバイスコレクションに追加する。ベクタの再割当を避けるために事前に領域を確保する。
 */
void ArmComponent::init_motor_devices(const std::vector<damiao_motor::MotorType>& motor_types,
                                      const std::vector<canid_t>& send_can_ids,
                                      const std::vector<canid_t>& recv_can_ids, bool use_fd) {
    // Reserve space to prevent vector reallocation that would invalidate motor
    // references
    motors_.reserve(motor_types.size());

    for (size_t i = 0; i < motor_types.size(); i++) {
        // First, create and store the motor in the vector
        motors_.emplace_back(motor_types[i], send_can_ids[i], recv_can_ids[i]);
        // Then create the device with a reference to the stored motor
        auto motor_device =
            std::make_shared<damiao_motor::DMCANDevice>(motors_.back(), CAN_SFF_MASK, use_fd);
        get_device_collection().add_device(motor_device);
    }
}

}  // namespace openarm::can::socket
