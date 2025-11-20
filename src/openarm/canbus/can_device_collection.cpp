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

#include <iostream>
#include <openarm/canbus/can_device_collection.hpp>
#include <openarm/canbus/can_socket.hpp>

namespace openarm::canbus {

/**
 * @brief コンストラクタ
 * @param can_socket このコレクションが使用する CAN ソケットへの参照
 *
 * CAN ソケットへの参照を保持する。
 */
CANDeviceCollection::CANDeviceCollection(CANSocket& can_socket) : can_socket_(can_socket) {}

/**
 * @brief デストラクタ
 *
 * 登録されたデバイスはこのクラスが破棄されても個別に管理されるため、
 * 特別な解放処理は行わない。
 */
CANDeviceCollection::~CANDeviceCollection() {}

/**
 * @brief デバイスをコレクションに追加する
 * @param device 追加するデバイス（shared_ptr）
 *
 * device が null の場合は何もしない。デバイスは受信 CAN ID をキーに登録される。
 */
void CANDeviceCollection::add_device(const std::shared_ptr<CANDevice>& device) {
    if (!device) return;

    // Add device to our collection
    canid_t device_id = device->get_recv_can_id();
    devices_[device_id] = device;
}

/**
 * @brief コレクションからデバイスを削除する
 * @param device 削除対象のデバイス（shared_ptr）
 *
 * device が null の場合は何もしない。存在する場合は受信 CAN ID をキーに削除する。
 */
void CANDeviceCollection::remove_device(const std::shared_ptr<CANDevice>& device) {
    if (!device) return;

    canid_t device_id = device->get_recv_can_id();
    auto it = devices_.find(device_id);
    if (it != devices_.end()) {
        // Remove from our collection
        devices_.erase(it);
    }
}

/**
 * @brief 受信した標準 CAN フレームを対応するデバイスへディスパッチする
 * @param frame 受信した CAN フレーム
 *
 * フレームの CAN ID をキーに登録済みデバイスを検索し、コールバックを実行する。
 * 未登録のデバイスの場合は無視する。
 */
void CANDeviceCollection::dispatch_frame_callback(can_frame& frame) {
    auto it = devices_.find(frame.can_id);
    if (it != devices_.end()) {
        it->second->callback(frame);
    }
    // Note: Silently ignore frames for unknown devices (this is normal in CAN
    // networks)
}

/**
 * @brief 受信した CAN FD フレームを対応するデバイスへディスパッチする
 * @param frame 受信した CAN FD フレーム
 *
 * フレームの CAN ID をキーに登録済みデバイスを検索し、コールバックを実行する。
 * 未登録のデバイスの場合は無視する。
 */
void CANDeviceCollection::dispatch_frame_callback(canfd_frame& frame) {
    auto it = devices_.find(frame.can_id);
    if (it != devices_.end()) {
        it->second->callback(frame);
    }
    // Note: Silently ignore frames for unknown devices (this is normal in CAN
    // networks)
}

}  // namespace openarm::canbus
