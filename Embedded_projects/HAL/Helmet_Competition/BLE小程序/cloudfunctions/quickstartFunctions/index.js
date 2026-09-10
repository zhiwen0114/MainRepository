const cloud = require("wx-server-sdk");

cloud.init({
  env: cloud.DYNAMIC_CURRENT_ENV,
});

const db = cloud.database();

const TEMPLATE_ID = "d4F12FYGWio-fwCnwHUZVcx5MmhXap-LCEqROoDccxA";
const CONTACT_DOC_ID = "primary";

async function ensureCollection(name) {
  try {
    await db.createCollection(name);
  } catch (error) {
    // The collection already exists in normal operation.
  }
}

async function getOpenId() {
  const wxContext = cloud.getWXContext();
  return {
    openid: wxContext.OPENID,
    appid: wxContext.APPID,
    unionid: wxContext.UNIONID,
  };
}

async function registerEmergencyContact(event) {
  await ensureCollection("emergency_contacts");
  const wxContext = cloud.getWXContext();
  const data = event.data || {};

  await db.collection("emergency_contacts").doc(CONTACT_DOC_ID).set({
    data: {
      openid: wxContext.OPENID,
      templateId: data.templateId || TEMPLATE_ID,
      subscribedAt: db.serverDate(),
    },
  });

  return {
    success: true,
    openid: wxContext.OPENID,
  };
}

async function sendSosAlert(event) {
  await ensureCollection("sos_events");
  await ensureCollection("emergency_contacts");

  const data = event.data || {};
  const eventId = data.id || `${Date.now()}`;
  const sosEvent = {
    id: eventId,
    time: data.time || "",
    reason: data.reason || "头盔摔倒求助",
    detail: data.detail || "收到头盔 0x2C 求救指令",
    deviceName: data.deviceName || "智能头盔",
    deviceId: data.deviceId || "",
    rssi: typeof data.rssi === "number" ? data.rssi : null,
    location: data.location || null,
    createdAt: db.serverDate(),
  };

  await db.collection("sos_events").doc(eventId).set({
    data: sosEvent,
  });

  let contact;
  try {
    const contactRes = await db.collection("emergency_contacts").doc(CONTACT_DOC_ID).get();
    contact = contactRes.data;
  } catch (error) {
    return {
      success: false,
      eventId,
      errMsg: "未设置紧急联系人，请先用联系人账号订阅",
    };
  }

  try {
    const sendResult = await cloud.openapi.subscribeMessage.send({
      touser: contact.openid,
      templateId: contact.templateId || TEMPLATE_ID,
      page: `pages/sosDetail/index?id=${encodeURIComponent(eventId)}`,
      miniprogramState: "developer",
      lang: "zh_CN",
      data: {
        time2: {
          value: sosEvent.time,
        },
        thing3: {
          value: "头盔摔倒求助",
        },
        thing5: {
          value: "摔倒求助",
        },
      },
    });

    await db.collection("sos_events").doc(eventId).update({
      data: {
        sendResult,
      },
    });

    return {
      success: sendResult.errCode === 0,
      eventId,
      sendResult,
      errMsg: sendResult.errMsg,
    };
  } catch (error) {
    await db.collection("sos_events").doc(eventId).update({
      data: {
        sendError: error,
      },
    });

    return {
      success: false,
      eventId,
      errMsg: error.errMsg || error.message || "订阅消息发送失败",
      error,
    };
  }
}

async function getSosEvent(event) {
  const id = event.data && event.data.id;
  if (!id) {
    return {
      success: false,
      errMsg: "缺少事故编号",
    };
  }

  try {
    const res = await db.collection("sos_events").doc(id).get();
    return {
      success: true,
      event: res.data,
    };
  } catch (error) {
    return {
      success: false,
      errMsg: error.errMsg || "事故记录不存在",
    };
  }
}

exports.main = async (event) => {
  switch (event.type) {
    case "getOpenId":
      return getOpenId();
    case "registerEmergencyContact":
      return registerEmergencyContact(event);
    case "sendSosAlert":
      return sendSosAlert(event);
    case "getSosEvent":
      return getSosEvent(event);
    default:
      return {
        success: false,
        errMsg: `Unknown function type: ${event.type}`,
    };
  }
};
