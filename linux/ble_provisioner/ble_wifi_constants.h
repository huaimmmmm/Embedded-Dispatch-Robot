#pragma once

// BlueZ 对象路径按适配器、应用、服务、特征和广播的层级排列。
// 本头文件仅供 BLE 实现使用；对外接口见 ble_wifi_service.h。
#define ADAPTER_PATH "/org/bluez/hci0"
#define APP_PATH "/com/licheervnano/demo"
#define SERVICE_PATH APP_PATH "/service0"
#define CHAR_PATH SERVICE_PATH "/char0"
#define STATUS_PATH SERVICE_PATH "/status0"
#define STATUS_UUID "12345678-1234-5678-1234-56789abcdef2"
#define ADV_PATH APP_PATH "/advertisement0"

// 手机端依赖以下 UUID；修改时需同步手机协议。
#define SERVICE_UUID "12345678-1234-5678-1234-56789abcdef0"
#define CHAR_UUID "12345678-1234-5678-1234-56789abcdef1"

// D-Bus 接口名称按对象管理器、服务、特征和广播排列。
#define OM_IFACE "org.freedesktop.DBus.ObjectManager"
#define SERVICE_IFACE "org.bluez.GattService1"
#define CHAR_IFACE "org.bluez.GattCharacteristic1"
#define ADV_IFACE "org.bluez.LEAdvertisement1"
