App({
  onLaunch() {
    this.globalData = {
      env: "cloud1-d5gjut8pt89a16287",
      appid: "wx6adaca0e6db8152c",
    };

    if (wx.cloud) {
      wx.cloud.init({
        env: this.globalData.env,
        traceUser: true,
      });
    }
  },
});
