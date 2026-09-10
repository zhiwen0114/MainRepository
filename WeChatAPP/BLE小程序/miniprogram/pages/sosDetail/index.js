Page({
  data: {
    loading: true,
    event: null,
    error: "",
  },

  onLoad(options) {
    const id = options.id || "";
    if (!id) {
      this.setData({
        loading: false,
        error: "缺少事故编号",
      });
      return;
    }

    wx.cloud.callFunction({
      name: "quickstartFunctions",
      data: {
        type: "getSosEvent",
        data: { id },
      },
      success: (res) => {
        const result = res.result || {};
        if (result.success && result.event) {
          this.setData({
            loading: false,
            event: result.event,
          });
        } else {
          this.setData({
            loading: false,
            error: result.errMsg || "未找到事故记录",
          });
        }
      },
      fail: (error) => {
        this.setData({
          loading: false,
          error: error.errMsg || "读取失败",
        });
      },
    });
  },

  copyLocation() {
    const location = this.data.event && this.data.event.location;
    if (!location) return;

    wx.setClipboardData({
      data: `${location.latitude}, ${location.longitude}`,
    });
  },
});
