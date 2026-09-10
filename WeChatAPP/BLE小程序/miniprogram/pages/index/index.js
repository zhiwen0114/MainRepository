const SERVICE_UUID = "0000FFE0-0000-1000-8000-00805F9B34FB";
const NOTIFY_UUID = "0000FFE1-0000-1000-8000-00805F9B34FB";
const SOS_BYTE = 0x1C;
const WEAK_SIGNAL_BYTE = 0x1D;
const TEMPLATE_ID = "d4F12FYGWio-fwCnwHUZVcx5MmhXap-LCEqROoDccxA";

const STORAGE = {
  settings: "helmet_settings",
  records: "helmet_records",
};

const DEFAULT_SETTINGS = {
  rssiThreshold: -80,
};

const TARGET_DEVICE_NAME = "HelmetG4";
const KEY_RECORD_TYPES = ["sos", "disconnect"];

function pad(value) {
  return String(value).padStart(2, "0");
}

function nowText() {
  const date = new Date();
  return `${date.getFullYear()}-${pad(date.getMonth() + 1)}-${pad(date.getDate())} ${pad(date.getHours())}:${pad(date.getMinutes())}:${pad(date.getSeconds())}`;
}

function bufferToHex(buffer) {
  return Array.prototype.map
    .call(new Uint8Array(buffer), (value) => value.toString(16).padStart(2, "0"))
    .join(" ")
    .toUpperCase();
}

function createRecord(type, title, detail, extra = {}) {
  return {
    id: `${Date.now()}-${Math.floor(Math.random() * 10000)}`,
    type,
    title,
    detail,
    time: nowText(),
    ...extra,
  };
}

function isTargetHelmet(device) {
  return (device.name || "").trim() === TARGET_DEVICE_NAME;
}

function sortDevices(devices) {
  return devices.sort((a, b) => {
    const aTarget = isTargetHelmet(a) ? 1 : 0;
    const bTarget = isTargetHelmet(b) ? 1 : 0;
    if (aTarget !== bTarget) {
      return bTarget - aTarget;
    }
    return b.RSSI - a.RSSI;
  });
}

function getKeyRecords(records) {
  return records.filter((record) => KEY_RECORD_TYPES.includes(record.type)).slice(0, 4);
}

Page({
  data: {
    templateId: TEMPLATE_ID,
    adapterReady: false,
    discovering: false,
    connecting: false,
    connected: false,
    deviceList: [],
    connectedDevice: null,
    serviceId: SERVICE_UUID,
    notifyId: NOTIFY_UUID,
    writeId: NOTIFY_UUID,
    latestHex: "--",
    latestRssi: null,
    weakCount: 0,
    weakAlarmOn: false,
    sosStatus: "等待头盔报警",
    contactStatus: "未设置紧急联系人",
    settings: DEFAULT_SETTINGS,
    settingsDraft: DEFAULT_SETTINGS,
    records: [],
    keyRecords: [],
  },

  onLoad() {
    const settings = {
      ...DEFAULT_SETTINGS,
      ...(wx.getStorageSync(STORAGE.settings) || {}),
    };
    const records = wx.getStorageSync(STORAGE.records) || [];

    this.setData({
      settings,
      settingsDraft: settings,
      records,
      keyRecords: getKeyRecords(records),
    });

    wx.onBluetoothAdapterStateChange((state) => {
      this.setData({
        adapterReady: state.available,
        discovering: state.discovering,
      });
    });

    wx.onBLEConnectionStateChange((res) => {
      const current = this.data.connectedDevice;
      if (current && current.deviceId === res.deviceId && !res.connected) {
        this.handleDisconnect("蓝牙连接断开");
      }
    });

    wx.onBLECharacteristicValueChange((res) => {
      this.handleHelmetData(res.value);
    });
  },

  onUnload() {
    this.stopRssiMonitor();
    this.stopWeakAlarm();
    wx.stopBluetoothDevicesDiscovery();

    if (this.data.connectedDevice) {
      wx.closeBLEConnection({
        deviceId: this.data.connectedDevice.deviceId,
      });
    }
  },

  initBluetooth() {
    wx.openBluetoothAdapter({
      success: () => {
        this.setData({ adapterReady: true });
        wx.showToast({ title: "蓝牙已初始化", icon: "success" });
      },
      fail: () => {
        wx.showModal({
          title: "蓝牙不可用",
          content: "请打开手机蓝牙，并允许微信使用蓝牙权限。部分安卓手机还需要开启定位权限才能扫描 BLE。",
          showCancel: false,
        });
      },
    });
  },

  startScan() {
    if (!this.data.adapterReady) {
      this.initBluetooth();
      return;
    }

    this.setData({
      deviceList: [],
      discovering: true,
    });

    wx.onBluetoothDeviceFound((res) => {
      const devices = [...this.data.deviceList];
      (res.devices || []).forEach((device) => {
        if (!device.deviceId) return;

        const item = {
          deviceId: device.deviceId,
          name: device.name || device.localName || "未命名设备",
          RSSI: typeof device.RSSI === "number" ? device.RSSI : -120,
        };
        const index = devices.findIndex((old) => old.deviceId === item.deviceId);
        if (index >= 0) {
          devices[index] = { ...devices[index], ...item };
        } else {
          devices.push(item);
        }
      });
      sortDevices(devices);
      this.setData({ deviceList: devices });
    });

    wx.startBluetoothDevicesDiscovery({
      allowDuplicatesKey: true,
      interval: 500,
      success: () => this.addRecord("scan", "开始搜索设备", "正在扫描附近 BLE 设备"),
      fail: (error) => this.addRecord("error", "搜索失败", error.errMsg),
    });
  },

  stopScan() {
    wx.stopBluetoothDevicesDiscovery({
      complete: () => this.setData({ discovering: false }),
    });
  },

  connectDevice(event) {
    const deviceId = event.currentTarget.dataset.id;
    const device = this.data.deviceList.find((item) => item.deviceId === deviceId);
    if (!device) return;

    this.stopScan();
    this.setData({ connecting: true });

    wx.createBLEConnection({
      deviceId,
      timeout: 10000,
      success: () => {
        this.setData({
          connected: true,
          connecting: false,
          connectedDevice: device,
          latestRssi: device.RSSI,
          serviceId: SERVICE_UUID,
          notifyId: NOTIFY_UUID,
          writeId: NOTIFY_UUID,
          deviceList: [],
        });
        this.addRecord("connect", "头盔已连接", `${device.name} / ${device.deviceId}`);
        this.enableHelmetNotify(device.deviceId);
        this.startRssiMonitor();
      },
      fail: (error) => {
        this.setData({ connecting: false });
        this.addRecord("error", "连接失败", error.errMsg);
      },
    });
  },

  disconnectDevice() {
    const device = this.data.connectedDevice;
    if (!device) return;

    wx.closeBLEConnection({
      deviceId: device.deviceId,
      complete: () => this.handleDisconnect("用户主动断开"),
    });
  },

  enableHelmetNotify(deviceId) {
    wx.notifyBLECharacteristicValueChange({
      deviceId,
      serviceId: SERVICE_UUID,
      characteristicId: NOTIFY_UUID,
      state: true,
      success: () => {
        this.addRecord("ble", "监听已开启", `Notify: ${NOTIFY_UUID}`);
        this.refreshWritableCharacteristic(deviceId, SERVICE_UUID);
      },
      fail: (error) => {
        this.addRecord("error", "监听失败", error.errMsg);
        this.discoverActualUuids(deviceId);
      },
    });
  },

  discoverActualUuids(deviceId) {
    wx.getBLEDeviceServices({
      deviceId,
      success: (serviceRes) => {
        const service = serviceRes.services.find((item) => item.isPrimary) || serviceRes.services[0];
        if (!service) return;

        wx.getBLEDeviceCharacteristics({
          deviceId,
          serviceId: service.uuid,
          success: (charRes) => {
            const notify = charRes.characteristics.find((item) => item.properties.notify || item.properties.indicate);
            const write = charRes.characteristics.find((item) => item.properties.write || item.properties.writeNoResponse);
            if (!notify) return;

            this.setData({
              serviceId: service.uuid,
              notifyId: notify.uuid,
              writeId: write ? write.uuid : notify.uuid,
            });

            wx.notifyBLECharacteristicValueChange({
              deviceId,
              serviceId: service.uuid,
              characteristicId: notify.uuid,
              state: true,
              success: () => this.addRecord("ble", "已使用实际 UUID 监听", `${service.uuid} / ${notify.uuid}`),
              fail: (error) => this.addRecord("error", "实际 UUID 监听失败", error.errMsg),
            });
          },
        });
      },
    });
  },

  refreshWritableCharacteristic(deviceId, serviceId) {
    wx.getBLEDeviceCharacteristics({
      deviceId,
      serviceId,
      success: (res) => {
        const write = res.characteristics.find((item) => item.properties.write || item.properties.writeNoResponse);
        if (write) {
          this.setData({ writeId: write.uuid });
        }
      },
    });
  },

  handleHelmetData(buffer) {
    const bytes = new Uint8Array(buffer);
    const hex = bufferToHex(buffer);
    this.setData({ latestHex: hex });
    this.addRecord("data", "收到头盔数据", hex);

    if (bytes.length && bytes[0] === SOS_BYTE) {
      this.handleSos();
    }
  },

  handleSos() {
    if (this.sosRunning) return;
    this.sosRunning = true;
    this.setData({ sosStatus: "求救发送中" });

    wx.getLocation({
      type: "gcj02",
      isHighAccuracy: true,
      success: (location) => this.sendSos(location),
      fail: (error) => {
        this.addRecord("sos", "头盔摔倒求助", `定位失败：${error.errMsg}`);
        this.sendSos(null);
      },
    });
  },

  sendSos(location) {
    const device = this.data.connectedDevice;
    const record = createRecord("sos", "头盔摔倒求助", "收到头盔 0x1C 求救指令", {
      reason: "头盔摔倒求助",
      deviceName: device ? device.name : "智能头盔",
      deviceId: device ? device.deviceId : "",
      rssi: this.data.latestRssi,
      location,
    });

    this.addRecordObject(record);

    wx.cloud.callFunction({
      name: "quickstartFunctions",
      data: {
        type: "sendSosAlert",
        data: record,
      },
      success: (res) => {
        const result = res.result || {};
        if (result.success) {
          this.setData({ sosStatus: "求救已发送" });
          this.addRecord("sos", "订阅消息已发送", `事故编号：${result.eventId || record.id}`);
        } else {
          this.setData({ sosStatus: "求救发送失败" });
          this.addRecord("error", "订阅消息发送失败", result.errMsg || "请检查紧急联系人是否已订阅");
        }
      },
      fail: (error) => {
        this.setData({ sosStatus: "求救发送失败" });
        this.addRecord("error", "云函数调用失败", error.errMsg);
      },
      complete: () => {
        this.sosRunning = false;
      },
    });
  },

  subscribeAsContact() {
    wx.requestSubscribeMessage({
      tmplIds: [TEMPLATE_ID],
      success: (res) => {
        if (res[TEMPLATE_ID] !== "accept") {
          this.setData({ contactStatus: "订阅未授权" });
          wx.showToast({ title: "未允许订阅", icon: "none" });
          return;
        }

        wx.cloud.callFunction({
          name: "quickstartFunctions",
          data: {
            type: "registerEmergencyContact",
            data: {
              templateId: TEMPLATE_ID,
            },
          },
          success: (cloudRes) => {
            if (cloudRes.result && cloudRes.result.success) {
              this.setData({ contactStatus: "已订阅 1 次 SOS 消息" });
              this.addRecord("contact", "紧急联系人已设置", "当前微信账号已保存为紧急联系人");
            } else {
              this.setData({ contactStatus: "紧急联系人保存失败" });
            }
          },
          fail: () => this.setData({ contactStatus: "紧急联系人保存失败" }),
        });
      },
      fail: (error) => {
        this.setData({ contactStatus: "订阅调用失败" });
        this.addRecord("error", "订阅失败", error.errMsg);
      },
    });
  },

  startRssiMonitor() {
    this.stopRssiMonitor();
    this.rssiTimer = setInterval(() => this.readRssi(), 500);
    this.readRssi();
  },

  stopRssiMonitor() {
    if (this.rssiTimer) {
      clearInterval(this.rssiTimer);
      this.rssiTimer = null;
    }
  },

  readRssi() {
    const device = this.data.connectedDevice;
    if (!device || typeof wx.getBLEDeviceRSSI !== "function") return;

    wx.getBLEDeviceRSSI({
      deviceId: device.deviceId,
      success: (res) => {
        const rssi = res.RSSI;
        const threshold = Number(this.data.settings.rssiThreshold);
        const weakCount = rssi < threshold ? this.data.weakCount + 1 : 0;

        this.setData({
          latestRssi: rssi,
          weakCount,
        });

        if (weakCount >= 3) {
          this.startWeakAlarm();
        } else if (weakCount === 0) {
          this.weakSignalCommandSent = false;
          this.stopWeakAlarm();
        }
      },
    });
  },

  startWeakAlarm() {
    if (this.data.weakAlarmOn) return;
    this.setData({ weakAlarmOn: true });
    this.addRecord("weak", "蓝牙信号过弱", `RSSI 连续低于 ${this.data.settings.rssiThreshold} dBm`);
    if (!this.weakSignalCommandSent) {
      this.weakSignalCommandSent = true;
      this.sendWeakSignalCommand();
    }

    if (!this.warningAudio) {
      this.warningAudio = wx.createInnerAudioContext();
      this.warningAudio.src = "/assets/beep.wav";
      this.warningAudio.loop = true;
    }
    this.warningAudio.play();
  },

  sendWeakSignalCommand() {
    const device = this.data.connectedDevice;
    if (!device) return;

    const buffer = new ArrayBuffer(1);
    new DataView(buffer).setUint8(0, WEAK_SIGNAL_BYTE);

    wx.writeBLECharacteristicValue({
      deviceId: device.deviceId,
      serviceId: this.data.serviceId || SERVICE_UUID,
      characteristicId: this.data.writeId || this.data.notifyId || NOTIFY_UUID,
      value: buffer,
      success: () => {
        this.addRecord("ble", "已发送弱信号指令", "向主控发送 0x1D");
      },
      fail: (error) => {
        this.addRecord("error", "弱信号指令发送失败", error.errMsg);
      },
    });
  },

  stopWeakAlarm() {
    if (!this.data.weakAlarmOn && !this.warningAudio) return;
    this.setData({ weakAlarmOn: false });
    if (this.warningAudio) {
      this.warningAudio.stop();
    }
  },

  handleDisconnect(reason) {
    const device = this.data.connectedDevice;
    const lastRssi = this.data.latestRssi;
    this.stopRssiMonitor();
    this.stopWeakAlarm();

    this.setData({
      connected: false,
      connecting: false,
      connectedDevice: null,
      latestRssi: null,
      weakCount: 0,
    });

    wx.getLocation({
      type: "gcj02",
      isHighAccuracy: true,
      success: (location) => {
        this.addRecord("disconnect", "蓝牙断开记录", reason, {
          deviceName: device ? device.name : "智能头盔",
          deviceId: device ? device.deviceId : "",
          rssi: lastRssi,
          location,
        });
      },
      fail: (error) => {
        this.addRecord("disconnect", "蓝牙断开记录", `${reason}；定位失败：${error.errMsg}`, {
          deviceName: device ? device.name : "智能头盔",
          deviceId: device ? device.deviceId : "",
          rssi: lastRssi,
        });
      },
    });
  },

  onThresholdInput(event) {
    this.setData({
      "settingsDraft.rssiThreshold": event.detail.value,
    });
  },

  saveSettings() {
    const rawValue = String(this.data.settingsDraft.rssiThreshold || "").trim();
    const threshold = Number(rawValue);

    if (!rawValue || Number.isNaN(threshold) || threshold >= 0) {
      wx.showToast({
        title: "请输入负数阈值",
        icon: "none",
      });
      return;
    }

    const settings = { rssiThreshold: threshold };
    wx.setStorageSync(STORAGE.settings, settings);
    this.setData({
      settings,
      settingsDraft: settings,
      weakCount: 0,
    });
    wx.showToast({ title: "阈值已保存", icon: "success" });
  },

  clearSosStatus() {
    this.setData({ sosStatus: "等待头盔报警" });
  },

  clearRecords() {
    wx.showModal({
      title: "清空记录",
      content: "确认清空本机事件记录？",
      success: (res) => {
        if (!res.confirm) return;
        wx.setStorageSync(STORAGE.records, []);
        this.setData({
          records: [],
          keyRecords: [],
        });
      },
    });
  },

  addRecord(type, title, detail, extra = {}) {
    this.addRecordObject(createRecord(type, title, detail, extra));
  },

  addRecordObject(record) {
    const records = [record, ...this.data.records].slice(0, 80);
    wx.setStorageSync(STORAGE.records, records);
    this.setData({
      records,
      keyRecords: getKeyRecords(records),
    });
  },
});
