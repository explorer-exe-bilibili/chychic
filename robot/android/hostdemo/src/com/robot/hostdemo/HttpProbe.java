package com.robot.hostdemo;

import java.net.HttpURLConnection;
import java.net.URL;

/**
 * 探测本机 host 的 HTTP 端口。
 *
 * 只做一次 GET /state，连接/读取各 1 秒，避免界面被网络卡住。
 * 200 表示 host 已起来（/state 是 teleop.py 提供的状态接口）。
 */
final class HttpProbe {

    private HttpProbe() {
    }

    /**
     * @param port 本机 HTTP 端口
     * @return true 表示 GET /state 返回 200
     */
    static boolean isUp(int port) {
        HttpURLConnection conn = null;
        try {
            URL url = new URL("http://127.0.0.1:" + port + "/state");
            conn = (HttpURLConnection) url.openConnection();
            conn.setConnectTimeout(1000);
            conn.setReadTimeout(1000);
            conn.setRequestMethod("GET");
            conn.setUseCaches(false);
            conn.setInstanceFollowRedirects(false);
            conn.setRequestProperty("Connection", "close");
            return conn.getResponseCode() == 200;
        } catch (Exception e) {
            return false;
        } finally {
            if (conn != null) {
                conn.disconnect();
            }
        }
    }
}
