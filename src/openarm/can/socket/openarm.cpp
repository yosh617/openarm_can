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
#include <openarm/can/socket/openarm.hpp>

namespace openarm::can::socket {

/**
 * @brief コンストラクタ
 * @param can_interface バインドする CAN インターフェース名
 * @param enable_fd CAN FD を有効にする場合は true
 *
 * CAN ソケットやマスターのデバイスコレクション、サブコンポーネントを生成する。
 */
OpenArm::OpenArm(const std::string& can_interface, bool enable_fd)
    : can_interface_(can_interface), enable_fd_(enable_fd) {
    can_socket_ = std::make_unique<canbus::CANSocket>(can_interface_, enable_fd_);
    master_can_device_collection_ = std::make_unique<canbus::CANDeviceCollection>(*can_socket_);
    arm_ = std::make_unique<ArmComponent>(*can_socket_);
    gripper_ = std::make_unique<GripperComponent>(*can_socket_);
}

/**
 * @brief 腕の複数モータを初期化して登録する
 * @param motor_types モータ種別の配列
 * @param send_can_ids 送信 CAN ID の配列
 * @param recv_can_ids 受信 CAN ID の配列
 */
void OpenArm::init_arm_motors(const std::vector<damiao_motor::MotorType>& motor_types,
                              const std::vector<uint32_t>& send_can_ids,
                              const std::vector<uint32_t>& recv_can_ids) {
    if (motor_types.size() != send_can_ids.size() || motor_types.size() != recv_can_ids.size()) {
        throw std::invalid_argument(
            "Motor types, send CAN IDs, and receive CAN IDs vectors must have the same size, "
            "currently: " +
            std::to_string(motor_types.size()) + ", " + std::to_string(send_can_ids.size()) + ", " +
            std::to_string(recv_can_ids.size()));
    }
    arm_->init_motor_devices(motor_types, send_can_ids, recv_can_ids, enable_fd_);
    register_dm_device_collection(*arm_);
}

/**
 * @brief グリッパのモータを初期化して登録する
 * @param motor_type モータの種類
 * @param send_can_id 送信 CAN ID
 * @param recv_can_id 受信 CAN ID
 */
void OpenArm::init_gripper_motor(damiao_motor::MotorType motor_type, uint32_t send_can_id,
                                 uint32_t recv_can_id) {
    gripper_->init_motor_device(motor_type, send_can_id, recv_can_id, enable_fd_);
    register_dm_device_collection(*gripper_);
}

/**
 * @brief サブの `DMDeviceCollection` をマスターに登録する
 * @param device_collection 登録するデバイスコレクション
 */
void OpenArm::register_dm_device_collection(damiao_motor::DMDeviceCollection& device_collection) {
    for (const auto& [id, device] : device_collection.get_device_collection().get_devices()) {
        master_can_device_collection_->add_device(device);
    }
    sub_dm_device_collections_.push_back(&device_collection);
}

/**
 * @brief すべてのサブコレクションのデバイスを有効化する
 */
void OpenArm::enable_all() {
    for (damiao_motor::DMDeviceCollection* device_collection : sub_dm_device_collections_) {
        device_collection->enable_all();
    }
}

/**
 * @brief すべてのサブコレクションのゼロ点設定を行う
 */
void OpenArm::set_zero_all() {
    for (damiao_motor::DMDeviceCollection* device_collection : sub_dm_device_collections_) {
        device_collection->set_zero_all();
    }
}

/**
 * @brief すべてのサブコレクションの状態を更新する
 */
void OpenArm::refresh_all() {
    for (damiao_motor::DMDeviceCollection* device_collection : sub_dm_device_collections_) {
        device_collection->refresh_all();
    }
}

/**
 * @brief 各サブコレクションの特定インデックスのデバイスを更新する
 * @param i 更新対象のインデックス
 */
void OpenArm::refresh_one(int i) {
    for (damiao_motor::DMDeviceCollection* device_collection : sub_dm_device_collections_) {
        device_collection->refresh_one(i);
    }
}

/**
 * @brief すべてのサブコレクションのデバイスを無効化する
 */
void OpenArm::disable_all() {
    for (damiao_motor::DMDeviceCollection* device_collection : sub_dm_device_collections_) {
        device_collection->disable_all();
    }
}

/**
 * @brief ソケットからフレームを受信してマスターコレクションへディスパッチする
 * @param timeout_us select に渡すタイムアウト（マイクロ秒）
 */
void OpenArm::recv_all(int timeout_us) {
    // The timeout for select() is set to timeout_us (default: 500 us).
    // Tuning this value may improve the performance but should be done with caution.

    // CAN FD
    if (enable_fd_) {
        canfd_frame response_frame;
        while (can_socket_->is_data_available(timeout_us) &&
               can_socket_->read_canfd_frame(response_frame)) {
            master_can_device_collection_->dispatch_frame_callback(response_frame);
        }
    }
    // CAN 2.0
    else {
        can_frame response_frame;
        while (can_socket_->is_data_available(timeout_us) &&
               can_socket_->read_can_frame(response_frame)) {
            master_can_device_collection_->dispatch_frame_callback(response_frame);
        }
    }
    // }
}

/**
 * @brief すべてのサブコレクションへパラメータ問い合わせを行う
 * @param RID 問い合わせる RID
 */
void OpenArm::query_param_all(int RID) {
    for (damiao_motor::DMDeviceCollection* device_collection : sub_dm_device_collections_) {
        device_collection->query_param_all(RID);
    }
}

/**
 * @brief すべてのサブコレクションのコールバックモードを設定する
 * @param callback_mode 設定するコールバックモード
 */
void OpenArm::set_callback_mode_all(damiao_motor::CallbackMode callback_mode) {
    for (damiao_motor::DMDeviceCollection* device_collection : sub_dm_device_collections_) {
        device_collection->set_callback_mode_all(callback_mode);
    }
}

}  // namespace openarm::can::socket
