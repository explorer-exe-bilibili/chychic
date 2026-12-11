package com.robot.hostdemo;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.ActivityNotFoundException;
import android.content.DialogInterface;
import android.content.Intent;
import android.content.SharedPreferences;
import android.content.res.Configuration;
import android.graphics.Color;
import android.graphics.Typeface;
import android.net.Uri;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.text.InputType;
import android.text.method.ScrollingMovementMethod;
import android.util.TypedValue;
import android.view.View;
import android.view.ViewGroup;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ProgressBar;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.InterfaceAddress;
import java.net.NetworkInterface;
import java.util.Collections;
import java.util.Enumeration;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * 考核助手主界面。
 *
 * 职责很单一：用 root 权限启动/停止 chroot 里的 host/teleop.py，然后让系统浏览器
 * 打开 http://127.0.0.1:8000/demo。界面没有 WebView，也不常驻后台。
 *
 * 线程约定：所有 su、文件、网络操作都丢到 worker 线程，结果通过 ui.post 回主线程。
 */
public class MainActivity extends Activity {

    /** chroot 根目录（Android 外部路径）。 */
    private static final String CHROOT_DIR = "/data/linux/ubuntu";
    /** teleop.py 在 chroot 内的路径。 */
    private static final String TELEOP_IN_CHROOT = "/opt/robot/host/teleop.py";
    /** teleop.py 的 Android 外部路径，用于存在性检查。 */
    private static final String TELEOP_ANDROID = CHROOT_DIR + TELEOP_IN_CHROOT;
    /** host 固定把日志写到这里。 */
    private static final String LOG_PATH = "/data/local/tmp/teleop.log";
    /** 启动脚本放在 App 私有目录，root 的 su 可以读取；普通 App 通常写不了 /data/local/tmp。 */
    private static final String SCRIPT_NAME = "start_host.sh";

    private static final String PREFS = "hostdemo";
    private static final String KEY_PORT = "port";
    private static final String KEY_CAMERA = "camera";
    private static final String KEY_HTTP_PORT = "http_port";
    private static final String DEF_PORT = "socket://127.0.0.1:9000";
    private static final String DEF_CAMERA = "uvc";
    private static final String DEF_HTTP_PORT = "8000";

    private static final int WAIT_START_MS = 45000;
    /** 等 Magisk 弹窗的时间；超时只提示，不杀 su，避免 Magisk 记成拒绝。 */
    private static final int SU_CHECK_TIMEOUT_SEC = 30;

    private final Handler ui = new Handler(Looper.getMainLooper());
    private final ExecutorService worker = Executors.newCachedThreadPool();
    /** 每次新操作自增；旧线程发现 id 变了就不再碰界面。 */
    private final AtomicInteger opSeq = new AtomicInteger();
    private final AtomicBoolean busy = new AtomicBoolean(false);
    private final AtomicBoolean checking = new AtomicBoolean(false);

    private SharedPreferences prefs;

    private TextView statusView;
    private TextView detailView;
    private TextView networkView;
    private TextView configView;
    private ProgressBar progress;
    private Button startRealBtn;
    private Button startSimBtn;
    private Button recheckBtn;
    private Button settingsBtn;

    private int defaultStatusColor;
    private int mutedColor;
    private int colorOk;
    private int colorErr;
    private int colorWarn;

    /** 最近一次环境检查的结果，只用于展示。 */
    private volatile boolean rootOk;
    private volatile boolean hostOk;
    private volatile boolean portUp;
    private volatile String rootText = "未检测";

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);

        prefs = getSharedPreferences(PREFS, MODE_PRIVATE);
        // 考核时手机放在车上，界面要一直亮着
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);

        boolean night = (getResources().getConfiguration().uiMode
                & Configuration.UI_MODE_NIGHT_MASK) == Configuration.UI_MODE_NIGHT_YES;
        mutedColor = night ? Color.rgb(176, 176, 176) : Color.rgb(96, 96, 96);
        colorOk = night ? Color.rgb(129, 199, 132) : Color.rgb(46, 125, 50);
        colorErr = night ? Color.rgb(239, 154, 154) : Color.rgb(198, 40, 40);
        colorWarn = night ? Color.rgb(255, 183, 77) : Color.rgb(239, 108, 0);

        buildUi();
        updateConfigUi();
        updateNetworkUi();
        checkEnvironment();
    }

    @Override
    protected void onResume() {
        super.onResume();
        updateNetworkUi();
        // 从浏览器回来时只刷新端口，不再触发 su 授权窗口
        if (!busy.get() && !checking.get()) {
            refreshPortOnly();
        }
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        worker.shutdownNow();
        ui.removeCallbacksAndMessages(null);
    }

    // ---------------------------------------------------------------------
    // 界面
    // ---------------------------------------------------------------------

    private void buildUi() {
        ScrollView scroll = new ScrollView(this);
        scroll.setFillViewport(true);

        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setPadding(dp(18), dp(16), dp(18), dp(28));
        scroll.addView(root, new ScrollView.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));

        TextView title = new TextView(this);
        title.setText("考核助手");
        title.setTextSize(TypedValue.COMPLEX_UNIT_SP, 28);
        title.setTypeface(Typeface.DEFAULT_BOLD);
        root.addView(title);

        TextView subtitle = new TextView(this);
        subtitle.setText("chroot 上位机启动器 · 中期考核");
        subtitle.setTextSize(TypedValue.COMPLEX_UNIT_SP, 13);
        subtitle.setTextColor(mutedColor);
        root.addView(subtitle);

        progress = new ProgressBar(this, null, android.R.attr.progressBarStyleHorizontal);
        progress.setIndeterminate(true);
        progress.setVisibility(View.GONE);
        LinearLayout.LayoutParams progressLp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, dp(4));
        progressLp.topMargin = dp(10);
        root.addView(progress, progressLp);

        statusView = new TextView(this);
        statusView.setTextSize(TypedValue.COMPLEX_UNIT_SP, 22);
        statusView.setTypeface(Typeface.DEFAULT_BOLD);
        statusView.setPadding(0, dp(12), 0, dp(4));
        statusView.setText("正在检测…");
        defaultStatusColor = statusView.getTextColors().getDefaultColor();
        root.addView(statusView);

        detailView = new TextView(this);
        detailView.setTextSize(TypedValue.COMPLEX_UNIT_SP, 13);
        detailView.setTypeface(Typeface.MONOSPACE);
        detailView.setLineSpacing(dp(2), 1.0f);
        detailView.setTextIsSelectable(true);
        root.addView(detailView);

        startRealBtn = makeButton("启动实车并打开考核页", 18, 56);
        startRealBtn.setTypeface(Typeface.DEFAULT_BOLD);
        LinearLayout.LayoutParams realLp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, dp(56));
        realLp.topMargin = dp(18);
        root.addView(startRealBtn, realLp);
        startRealBtn.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                startHost(true);
            }
        });

        startSimBtn = makeButton("无车演示（sim，不开相机）", 15, 50);
        LinearLayout.LayoutParams simLp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, dp(50));
        simLp.topMargin = dp(8);
        root.addView(startSimBtn, simLp);
        startSimBtn.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                startHost(false);
            }
        });

        root.addView(sectionLabel("运行控制"));

        Button stopBtn = smallButton("停止 host");
        stopBtn.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                stopHost();
            }
        });
        Button demoBtn = smallButton("打开考核页");
        demoBtn.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                openPage("/demo");
            }
        });
        root.addView(buttonRow(stopBtn, demoBtn));

        Button remoteBtn = smallButton("打开遥控页");
        remoteBtn.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                openPage("/");
            }
        });
        Button logBtn = smallButton("日志");
        logBtn.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                showLogDialog();
            }
        });
        settingsBtn = smallButton("设置");
        settingsBtn.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                showSettings();
            }
        });
        root.addView(buttonRow(remoteBtn, logBtn, settingsBtn));

        recheckBtn = makeButton("重新检测 root / host / 端口", 14, 44);
        LinearLayout.LayoutParams recheckLp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, dp(44));
        recheckLp.topMargin = dp(4);
        root.addView(recheckBtn, recheckLp);
        recheckBtn.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                checkEnvironment();
            }
        });

        root.addView(sectionLabel("局域网"));
        networkView = new TextView(this);
        networkView.setTextSize(TypedValue.COMPLEX_UNIT_SP, 14);
        networkView.setTypeface(Typeface.MONOSPACE);
        root.addView(networkView);

        root.addView(sectionLabel("当前设置"));
        configView = new TextView(this);
        configView.setTextSize(TypedValue.COMPLEX_UNIT_SP, 13);
        configView.setTypeface(Typeface.MONOSPACE);
        configView.setTextIsSelectable(true);
        configView.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                showSettings();
            }
        });
        root.addView(configView);

        TextView footer = new TextView(this);
        footer.setText("页面由系统浏览器打开，App 内没有 WebView。\n"
                + "启动脚本：App 私有目录/" + SCRIPT_NAME + "\n"
                + "运行日志：" + LOG_PATH);
        footer.setTextSize(TypedValue.COMPLEX_UNIT_SP, 12);
        footer.setTextColor(mutedColor);
        footer.setPadding(0, dp(18), 0, 0);
        root.addView(footer);

        setContentView(scroll);
    }

    private Button makeButton(String text, float textSizeSp, int heightDp) {
        Button b = new Button(this);
        b.setText(text);
        b.setTextSize(TypedValue.COMPLEX_UNIT_SP, textSizeSp);
        b.setAllCaps(false);
        b.setMinHeight(dp(heightDp));
        return b;
    }

    private Button smallButton(String text) {
        Button b = makeButton(text, 14, 46);
        b.setPadding(dp(6), 0, dp(6), 0);
        return b;
    }

    private LinearLayout buttonRow(Button... buttons) {
        LinearLayout row = new LinearLayout(this);
        row.setOrientation(LinearLayout.HORIZONTAL);
        row.setPadding(0, dp(4), 0, 0);
        for (Button b : buttons) {
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, dp(46), 1f);
            lp.setMargins(dp(3), 0, dp(3), 0);
            row.addView(b, lp);
        }
        return row;
    }

    private TextView sectionLabel(String text) {
        TextView tv = new TextView(this);
        tv.setText(text);
        tv.setTextSize(TypedValue.COMPLEX_UNIT_SP, 13);
        tv.setTextColor(mutedColor);
        tv.setPadding(0, dp(18), 0, dp(4));
        return tv;
    }

    private int dp(int value) {
        return Math.round(value * getResources().getDisplayMetrics().density);
    }

    private void setStatus(String text, int color) {
        statusView.setText(text);
        statusView.setTextColor(color == 0 ? defaultStatusColor : color);
    }

    private void setDetail(String text) {
        detailView.setText(text);
    }

    private void setBusyUi(boolean isBusy) {
        progress.setVisibility(isBusy ? View.VISIBLE : View.GONE);
        startRealBtn.setEnabled(!isBusy);
        startSimBtn.setEnabled(!isBusy);
        settingsBtn.setEnabled(!isBusy);
        recheckBtn.setEnabled(!isBusy && !checking.get());
    }

    private void finishBusy() {
        busy.set(false);
        setBusyUi(false);
    }

    private void toast(String text) {
        Toast.makeText(this, text, Toast.LENGTH_LONG).show();
    }

    // ---------------------------------------------------------------------
    // 环境检查
    // ---------------------------------------------------------------------

    /** 后台检查 root、host 文件和端口，结果回主线程显示。 */
    private void checkEnvironment() {
        if (busy.get()) {
            toast("正在执行启动/停止操作，请稍候");
            return;
        }
        if (checking.getAndSet(true)) {
            return;
        }

        final int id = opSeq.incrementAndGet();
        setStatus("正在检测…", 0);
        setDetail("检查 root、host 文件和 HTTP 端口…\n"
                + "首次使用时，请在 Magisk 弹窗里点「允许」。");
        recheckBtn.setEnabled(false);

        worker.execute(new Runnable() {
            @Override
            public void run() {
                final int httpPort = httpPort();
                final boolean up = HttpProbe.isUp(httpPort);
                ui.post(new Runnable() {
                    @Override
                    public void run() {
                        if (id != opSeq.get()) {
                            return;
                        }
                        portUp = up;
                        if (up) {
                            setStatus("● 服务运行中", colorOk);
                            setDetail("端口 " + httpPort + " 已有服务在响应。\n"
                                    + "可以直接点「打开考核页」，不会重复启动。\n\n"
                                    + "正在检查 root 和 host…");
                        }
                    }
                });

                Shell.Result su = Shell.su("id", SU_CHECK_TIMEOUT_SEC, false);
                final boolean isRoot = su.isRoot();
                final boolean hasHost = isRoot && hostFileExists();
                final String suText = describeRoot(su);

                ui.post(new Runnable() {
                    @Override
                    public void run() {
                        checking.set(false);
                        if (id != opSeq.get()) {
                            if (!busy.get()) {
                                recheckBtn.setEnabled(true);
                            }
                            return;
                        }
                        rootOk = isRoot;
                        hostOk = hasHost;
                        rootText = suText;
                        recheckBtn.setEnabled(!busy.get());
                        updateEnvUi();
                    }
                });
            }
        });
    }

    /** 只探测端口，不触发 su，用于 onResume 和设置保存后刷新。 */
    private void refreshPortOnly() {
        final int id = opSeq.get();
        worker.execute(new Runnable() {
            @Override
            public void run() {
                final boolean up = HttpProbe.isUp(httpPort());
                ui.post(new Runnable() {
                    @Override
                    public void run() {
                        if (busy.get() || checking.get() || id != opSeq.get()) {
                            return;
                        }
                        if (portUp != up) {
                            portUp = up;
                            updateEnvUi();
                        }
                    }
                });
            }
        });
    }

    private String describeRoot(Shell.Result r) {
        if (r.isRoot()) {
            return "已授权（uid=0）";
        }
        if (r.timedOut) {
            return "等待授权超时（Magisk 弹窗可能还开着）";
        }
        if (r.error != null) {
            return "su 不可用（" + r.error + "）";
        }
        String first = firstLine(r.output);
        if (first.isEmpty()) {
            return "未授权（su 退出码 " + r.exitCode + "）";
        }
        return "未授权（" + first + "）";
    }

    private boolean hostFileExists() {
        Shell.Result r = Shell.su(
                "if [ -f " + TELEOP_ANDROID + " ]; then echo HOST_FOUND; else echo HOST_MISSING; fi", 8);
        return r.output.contains("HOST_FOUND");
    }

    private void updateEnvUi() {
        int hp = httpPort();
        StringBuilder sb = new StringBuilder();
        sb.append("root  : ").append(rootText).append('\n');
        if (rootOk) {
            sb.append("host  : ");
            sb.append(hostOk ? "已找到 " + TELEOP_IN_CHROOT : "未找到 " + TELEOP_ANDROID);
            sb.append('\n');
        } else {
            sb.append("host  : 待 root 授权后检查\n");
        }
        sb.append("端口  : ").append(hp).append(portUp ? " 运行中" : " 未监听").append('\n');
        if (portUp) {
            sb.append("        服务已在运行，启动按钮不会重复拉起进程\n");
        }
        if (!rootOk) {
            sb.append("\n提示：在 Magisk 弹窗点「允许」后点「重新检测」。\n"
                    + "没有弹窗时：Magisk → 超级用户 → 考核助手 → 允许。");
            if (rootText.contains("Permission denied")) {
                sb.append("\n注意：Magisk 里已有拒绝记录，需要进 Magisk → 超级用户\n"
                        + "把「考核助手」改为允许，再点重新检测。");
            }
        }
        if (rootOk && !hostOk) {
            sb.append("\n提示：host 未部署，先在电脑上执行\n"
                    + "robot/deploy/android/deploy.ps1");
        }
        setDetail(sb.toString());

        if (portUp) {
            setStatus("● 服务运行中", colorOk);
        } else if (rootOk && hostOk) {
            setStatus("○ 服务未启动", 0);
        } else if (!rootOk) {
            setStatus("△ 需要 root 授权", colorWarn);
        } else {
            setStatus("△ host 未部署", colorErr);
        }
    }

    // ---------------------------------------------------------------------
    // 启动 / 停止
    // ---------------------------------------------------------------------

    /**
     * 启动 host 并等待 HTTP 端口。
     *
     * @param real true=实车（使用设置里的 port/camera）；false=无车演示（固定 sim、不传 camera）
     */
    private void startHost(final boolean real) {
        if (busy.getAndSet(true)) {
            toast("正在执行启动/停止操作，请稍候");
            return;
        }

        final String port = real ? prefs.getString(KEY_PORT, DEF_PORT).trim() : "sim";
        final String camera = real ? prefs.getString(KEY_CAMERA, DEF_CAMERA).trim() : "";
        final int httpPort = httpPort();

        if (port.isEmpty()) {
            finishBusy();
            toast("port 不能为空，请先在设置里填写");
            return;
        }
        if (hasLineBreak(port) || hasLineBreak(camera)) {
            finishBusy();
            toast("port / camera 不能包含换行");
            return;
        }

        final int id = opSeq.incrementAndGet();
        final String label = real ? "实车" : "无车演示";
        setBusyUi(true);
        setStatus("正在启动" + label + "…", colorWarn);
        setDetail("先确认端口 " + httpPort + " 是否已在运行…\n"
                + "本次参数：port=" + port + "  camera=" + (camera.isEmpty() ? "（不传）" : camera));

        worker.execute(new Runnable() {
            @Override
            public void run() {
                // 1) 已有服务：绝不重复启动，只允许打开页面
                if (HttpProbe.isUp(httpPort)) {
                    ui.post(new Runnable() {
                        @Override
                        public void run() {
                            if (id != opSeq.get()) {
                                return;
                            }
                            finishBusy();
                            portUp = true;
                            updateEnvUi();
                            setStatus("● 服务运行中（未重复启动）", colorOk);
                            setDetail("端口 " + httpPort + " 已有 teleop 在跑，本次没有重启进程。\n"
                                    + "直接打开考核页即可。");
                            showAlreadyRunningDialog(httpPort);
                        }
                    });
                    return;
                }

                // 2) root 授权
                Shell.Result su = Shell.su("id", SU_CHECK_TIMEOUT_SEC, false);
                if (!su.isRoot()) {
                    final String why = describeRoot(su);
                    ui.post(new Runnable() {
                        @Override
                        public void run() {
                            if (id != opSeq.get()) {
                                return;
                            }
                            finishBusy();
                            rootOk = false;
                            rootText = why;
                            setStatus("△ 需要 root 授权", colorWarn);
                            setDetail("App 通过 Magisk su 启动 chroot，当前没能执行 su。\n\n"
                                    + "1. 在 Magisk 弹窗点「允许」\n"
                                    + "2. 回到本页点「重新检测」\n"
                                    + "3. 没有弹窗时：Magisk → 超级用户 → 考核助手 → 允许");
                            showRootDialog();
                        }
                    });
                    return;
                }

                // 3) host 文件
                if (!hostFileExists()) {
                    ui.post(new Runnable() {
                        @Override
                        public void run() {
                            if (id != opSeq.get()) {
                                return;
                            }
                            finishBusy();
                            rootOk = true;
                            hostOk = false;
                            rootText = "已授权（uid=0）";
                            updateEnvUi();
                            showHostMissingDialog();
                        }
                    });
                    return;
                }

                // 4) 先停旧进程；[t] 防止 pkill 匹配到自己的 shell
                Shell.su("pkill -f '[t]eleop.py'", 10);
                if (id != opSeq.get() || !busy.get()) {
                    return;
                }

                // 5) 生成启动脚本：普通 App 一般写不了 /data/local/tmp，
                //    所以写到私有目录，root 的 sh 可以读取。
                final File script = scriptFile();
                final String content = buildStartScript(port, camera, httpPort);
                try {
                    writeUtf8(script, content);
                } catch (IOException e) {
                    final String message = e.getMessage() == null ? e.getClass().getSimpleName() : e.getMessage();
                    ui.post(new Runnable() {
                        @Override
                        public void run() {
                            if (id != opSeq.get()) {
                                return;
                            }
                            finishBusy();
                            setStatus("✕ 启动失败：无法写脚本", colorErr);
                            setDetail("写入 " + script.getAbsolutePath() + " 失败：\n" + message);
                            showTextDialog("启动失败", "无法写入启动脚本：\n" + message);
                        }
                    });
                    return;
                }

                if (id != opSeq.get() || !busy.get()) {
                    return;
                }

                // 6) 用 su 执行脚本，脚本内部有 pkill + chroot + nohup
                final String scriptPath = script.getAbsolutePath();
                final long startAt = System.currentTimeMillis();
                Shell.Result run = Shell.su("sh " + Shell.quote(scriptPath), 12, false);

                if (id != opSeq.get() || !busy.get()) {
                    // 启动过程中被「停止」打断，补一刀
                    Shell.su("pkill -f '[t]eleop.py'", 10);
                    return;
                }

                // 7) 最多等 45 秒；每秒 GET /state
                final long deadline = startAt + WAIT_START_MS;
                boolean ok = false;
                boolean canceled = false;
                while (System.currentTimeMillis() < deadline) {
                    if (id != opSeq.get() || !busy.get()) {
                        canceled = true;
                        break;
                    }
                    if (HttpProbe.isUp(httpPort)) {
                        ok = true;
                        break;
                    }
                    final int left = (int) Math.max(0,
                            (deadline - System.currentTimeMillis() + 999) / 1000);
                    ui.post(new Runnable() {
                        @Override
                        public void run() {
                            if (id != opSeq.get()) {
                                return;
                            }
                            setDetail("启动脚本已执行，等待 http://127.0.0.1:" + httpPort + "/state …\n"
                                    + "剩余 " + left + " 秒\n"
                                    + "脚本：" + scriptPath + "\n"
                                    + "日志：" + LOG_PATH);
                        }
                    });
                    try {
                        Thread.sleep(1000);
                    } catch (InterruptedException e) {
                        Thread.currentThread().interrupt();
                        canceled = true;
                        break;
                    }
                }

                if (canceled) {
                    return;
                }

                if (ok) {
                    ui.post(new Runnable() {
                        @Override
                        public void run() {
                            if (id != opSeq.get()) {
                                return;
                            }
                            finishBusy();
                            rootOk = true;
                            hostOk = true;
                            portUp = true;
                            updateEnvUi();
                            setStatus("● 服务运行中 · " + label, colorOk);
                            setDetail("启动成功，正在用系统浏览器打开考核页。\n"
                                    + "脚本：" + scriptPath + "\n"
                                    + "参数：--port " + Shell.quote(port)
                                    + (camera.isEmpty() ? "（不传 --camera）" : " --camera " + Shell.quote(camera))
                                    + " --http-port " + httpPort + "\n"
                                    + "日志：" + LOG_PATH);
                            openUrl(baseUrl(httpPort) + "/demo");
                        }
                    });
                } else {
                    final String reason = buildFailureReason(run, httpPort);
                    ui.post(new Runnable() {
                        @Override
                        public void run() {
                            if (id != opSeq.get()) {
                                return;
                            }
                            finishBusy();
                            portUp = false;
                            setStatus("✕ 启动失败", colorErr);
                            setDetail(reason + "\n\n日志：" + LOG_PATH);
                            showFailureLog(id, reason);
                        }
                    });
                }
            }
        });
    }

    /** 停止带 teleop.py 的进程，并把状态改为已停止。 */
    private void stopHost() {
        final int id = opSeq.incrementAndGet();
        busy.set(true);
        setBusyUi(true);
        setStatus("正在停止…", colorWarn);
        setDetail("执行 pkill -f '[t]eleop.py'…");

        worker.execute(new Runnable() {
            @Override
            public void run() {
                Shell.Result r = Shell.su("pkill -f '[t]eleop.py'", 12);
                int hp = httpPort();
                boolean still = HttpProbe.isUp(hp);
                for (int i = 0; i < 6 && still; i++) {
                    try {
                        Thread.sleep(500);
                    } catch (InterruptedException e) {
                        Thread.currentThread().interrupt();
                        break;
                    }
                    still = HttpProbe.isUp(hp);
                }
                final boolean remain = still;
                final String extra = describeStopResult(r);

                ui.post(new Runnable() {
                    @Override
                    public void run() {
                        if (id != opSeq.get()) {
                            return;
                        }
                        finishBusy();
                        portUp = remain;
                        setStatus("● 已停止", colorOk);
                        StringBuilder sb = new StringBuilder();
                        sb.append(remain
                                ? "已发送停止命令，但端口 " + httpPort() + " 仍有响应。\n可以再点一次「停止 host」。"
                                : "teleop.py 已停止，端口 " + httpPort() + " 已释放。");
                        if (!extra.isEmpty()) {
                            sb.append('\n').append(extra);
                        }
                        setDetail(sb.toString());
                    }
                });
            }
        });
    }

    private String describeStopResult(Shell.Result r) {
        if (r.timedOut) {
            return "注意：停止命令超时，可能需要 root 授权。";
        }
        if (r.error != null) {
            return "注意：su 不可用（" + r.error + "）。";
        }
        String out = r.output.toLowerCase();
        if (out.contains("permission denied") || out.contains("not allowed")) {
            return "注意：su 被拒绝，请在 Magisk 中授权。";
        }
        return "";
    }

    private String buildFailureReason(Shell.Result run, int httpPort) {
        StringBuilder sb = new StringBuilder();
        sb.append("45 秒内没有等到 8000 端口响应。");
        if (httpPort != 8000) {
            sb.setLength(0);
            sb.append("45 秒内没有等到 ").append(httpPort).append(" 端口响应。");
        }
        if (run.timedOut) {
            sb.append("\n启动脚本执行超时。");
        }
        if (run.error != null) {
            sb.append("\n执行脚本失败：").append(run.error);
        }
        if (!run.output.isEmpty()) {
            sb.append("\n脚本输出：").append(limit(run.output, 600));
        }
        sb.append("\n\n检查项：root 授权、host 是否部署、port/camera 是否被占用。");
        return sb.toString();
    }

    // ---------------------------------------------------------------------
    // 启动脚本
    // ---------------------------------------------------------------------

    /**
     * 生成 /data/user/0/com.robot.hostdemo/files/start_host.sh。
     *
     * sim 时不传 --camera（teleop 默认不开视觉），避免空字符串引号在 su 里被剥掉后
     * 误用默认参数；实车 uvc 时才传 --camera。所有参数都用单引号包住。
     */
    private String buildStartScript(String port, String camera, int httpPort) {
        StringBuilder sb = new StringBuilder(512);
        sb.append("#!/system/bin/sh\n");
        sb.append("# 由考核助手生成，每次启动都会覆盖本文件。\n");
        sb.append("# 不直接整串塞给 su -c，避免空引号被剥掉。\n");
        // 手机重启后 chroot 里的 /dev、/proc、/sys 会全部丢失；必须每次启动前
        // 重新 bind，否则 UVC 看不到 /dev/bus/usb，vision 也会缺 /sys。
        sb.append("ROOT=").append(CHROOT_DIR).append("\n");
        sb.append("mkdir -p $ROOT/dev $ROOT/proc $ROOT/sys\n");
        sb.append("mountpoint -q $ROOT/dev || mount --bind /dev $ROOT/dev\n");
        sb.append("mountpoint -q $ROOT/proc || mount --bind /proc $ROOT/proc\n");
        sb.append("mountpoint -q $ROOT/sys || mount --bind /sys $ROOT/sys\n");
        sb.append("pkill -f '[t]eleop.py'\n");
        sb.append("chroot ").append(CHROOT_DIR)
                .append(" /usr/bin/env -i PATH=/usr/bin:/bin HOME=/root ")
                .append("nohup python3 ").append(TELEOP_IN_CHROOT)
                .append(" --port ").append(Shell.quote(port));
        if (camera != null && !camera.isEmpty()) {
            sb.append(" --camera ").append(Shell.quote(camera));
        }
        sb.append(" --http-port ").append(httpPort)
                .append(" > ").append(LOG_PATH).append(" 2>&1 &\n");
        return sb.toString();
    }

    private File scriptFile() {
        return new File(getFilesDir(), SCRIPT_NAME);
    }

    private void writeUtf8(File file, String content) throws IOException {
        FileOutputStream out = null;
        try {
            out = new FileOutputStream(file, false);
            out.write(content.getBytes("UTF-8"));
            out.flush();
            out.getFD().sync();
        } finally {
            if (out != null) {
                try {
                    out.close();
                } catch (IOException ignored) {
                }
            }
        }
        // root 的 sh 要读它；root 通常无视文件权限，这里显式放开本 App 文件即可
        try {
            file.setReadable(true, false);
        } catch (SecurityException ignored) {
        }
    }

    // ---------------------------------------------------------------------
    // 页面 / 对话框
    // ---------------------------------------------------------------------

    private int httpPort() {
        String s = prefs.getString(KEY_HTTP_PORT, DEF_HTTP_PORT).trim();
        try {
            int v = Integer.parseInt(s);
            if (v > 0 && v < 65536) {
                return v;
            }
        } catch (NumberFormatException ignored) {
        }
        return 8000;
    }

    private String baseUrl(int port) {
        return "http://127.0.0.1:" + port;
    }

    private void openPage(String path) {
        int hp = httpPort();
        if (!portUp) {
            toast("端口 " + hp + " 还没有响应，仍尝试打开页面");
        }
        openUrl(baseUrl(hp) + path);
    }

    private void openUrl(String url) {
        try {
            Intent intent = new Intent(Intent.ACTION_VIEW, Uri.parse(url));
            intent.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK);
            startActivity(intent);
        } catch (ActivityNotFoundException e) {
            showTextDialog("没有可用浏览器", "请手动在浏览器打开：\n" + url);
        } catch (Exception e) {
            showTextDialog("打开页面失败", "URL：" + url + "\n" + e.getMessage());
        }
    }

    private void showAlreadyRunningDialog(final int hp) {
        new AlertDialog.Builder(this)
                .setTitle("服务已在运行")
                .setMessage("端口 " + hp + " 已有 teleop 在跑，本次没有重复启动。\n\n现在打开考核页？")
                .setPositiveButton("打开考核页", new DialogInterface.OnClickListener() {
                    @Override
                    public void onClick(DialogInterface dialog, int which) {
                        openUrl(baseUrl(hp) + "/demo");
                    }
                })
                .setNegativeButton("取消", null)
                .show();
    }

    private void showRootDialog() {
        new AlertDialog.Builder(this)
                .setTitle("需要 root 授权")
                .setMessage("App 通过 Magisk su 启动 chroot 里的 host，当前没能执行 su。\n\n"
                        + "1. 在 Magisk 弹窗点「允许」\n"
                        + "2. 回到本页点「重新检测」\n"
                        + "3. 没有弹窗时：Magisk → 超级用户 → 考核助手 → 允许\n"
                        + "4. 如果之前误点过拒绝：在 Magisk → 超级用户里把「考核助手」\n"
                        + "   改回允许，再点重新检测\n\n"
                        + "注意：不要在没授权时反复点启动。")
                .setPositiveButton("重新检测", new DialogInterface.OnClickListener() {
                    @Override
                    public void onClick(DialogInterface dialog, int which) {
                        checkEnvironment();
                    }
                })
                .setNegativeButton("知道了", null)
                .show();
    }

    private void showHostMissingDialog() {
        new AlertDialog.Builder(this)
                .setTitle("host 未部署")
                .setMessage("没有找到：\n" + TELEOP_ANDROID + "\n\n"
                        + "先在电脑上部署 host：\n"
                        + "cd robot\\deploy\\android\n"
                        + ".\\deploy.ps1\n\n"
                        + "部署脚本会推送代码并运行 selfcheck；成功后回到本页点「重新检测」。")
                .setPositiveButton("知道了", null)
                .show();
    }

    private void showFailureLog(final int id, final String reason) {
        worker.execute(new Runnable() {
            @Override
            public void run() {
                final String log = tailLog(80);
                ui.post(new Runnable() {
                    @Override
                    public void run() {
                        if (id != opSeq.get()) {
                            return;
                        }
                        showTextDialog("启动失败 · teleop 日志",
                                reason + "\n\n--- " + LOG_PATH + "（最后 80 行）---\n" + log);
                    }
                });
            }
        });
    }

    private void showLogDialog() {
        LinearLayout box = new LinearLayout(this);
        box.setOrientation(LinearLayout.VERTICAL);
        box.setPadding(dp(16), dp(10), dp(16), dp(4));

        TextView head = new TextView(this);
        head.setText("脚本：" + scriptFile().getAbsolutePath() + "\n日志：" + LOG_PATH);
        head.setTextSize(TypedValue.COMPLEX_UNIT_SP, 11);
        head.setTextColor(mutedColor);
        head.setTypeface(Typeface.MONOSPACE);
        head.setTextIsSelectable(true);
        box.addView(head);

        final TextView body = new TextView(this);
        body.setTextSize(TypedValue.COMPLEX_UNIT_SP, 11);
        body.setTypeface(Typeface.MONOSPACE);
        body.setText("读取中…");
        body.setTextIsSelectable(true);
        body.setPadding(0, dp(8), 0, 0);
        body.setMovementMethod(new ScrollingMovementMethod());

        ScrollView scroll = new ScrollView(this);
        scroll.addView(body, new ScrollView.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));
        box.addView(scroll, new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, dp(360)));

        final AlertDialog dialog = new AlertDialog.Builder(this)
                .setTitle("teleop 日志（最后 80 行）")
                .setView(box)
                .setPositiveButton("关闭", null)
                .setNeutralButton("刷新", null)
                .create();

        final Handler logHandler = new Handler(Looper.getMainLooper());
        final AtomicBoolean alive = new AtomicBoolean(true);
        final AtomicBoolean loading = new AtomicBoolean(false);
        final Runnable tick = new Runnable() {
            @Override
            public void run() {
                if (!alive.get() || !dialog.isShowing()) {
                    return;
                }
                loadLog(body, alive, loading);
                logHandler.postDelayed(this, 2000);
            }
        };

        dialog.setOnDismissListener(new DialogInterface.OnDismissListener() {
            @Override
            public void onDismiss(DialogInterface d) {
                alive.set(false);
                logHandler.removeCallbacks(tick);
            }
        });
        dialog.setOnShowListener(new DialogInterface.OnShowListener() {
            @Override
            public void onShow(DialogInterface d) {
                dialog.getButton(AlertDialog.BUTTON_NEUTRAL).setOnClickListener(new View.OnClickListener() {
                    @Override
                    public void onClick(View v) {
                        loadLog(body, alive, loading);
                    }
                });
            }
        });
        dialog.show();
        logHandler.post(tick);
    }

    private void loadLog(final TextView target, final AtomicBoolean alive,
            final AtomicBoolean loading) {
        // 日志每 2 秒自动刷新；上一次 tail 还没回来时跳过，避免 su 请求堆积
        if (!loading.compareAndSet(false, true)) {
            return;
        }
        worker.execute(new Runnable() {
            @Override
            public void run() {
                final String log = tailLog(80);
                ui.post(new Runnable() {
                    @Override
                    public void run() {
                        loading.set(false);
                        if (alive.get()) {
                            target.setText(log);
                        }
                    }
                });
            }
        });
    }

    /** 读取 /data/local/tmp/teleop.log 最后 lines 行；失败时返回可读的中文提示。 */
    private String tailLog(int lines) {
        if (!rootOk) {
            // 不要为了读日志反复触发 Magisk 弹窗
            return "（需要 root 授权才能读取日志：请在 Magisk 允许后点「重新检测」）";
        }
        Shell.Result r = Shell.su("tail -n " + lines + " " + LOG_PATH + " 2>/dev/null", 15);
        String out = r.output == null ? "" : r.output.trim();
        if (out.isEmpty()) {
            if (r.timedOut) {
                return "（读取日志超时：可能需要 root 授权）";
            }
            if (r.error != null) {
                return "（读取日志失败：" + r.error + "）";
            }
            return "（暂无日志：文件不存在或为空）";
        }
        return out;
    }

    private void showTextDialog(String title, String text) {
        TextView body = new TextView(this);
        body.setText(text);
        body.setTextSize(TypedValue.COMPLEX_UNIT_SP, 11);
        body.setTypeface(Typeface.MONOSPACE);
        body.setTextIsSelectable(true);
        body.setPadding(dp(12), dp(8), dp(12), dp(8));
        body.setMovementMethod(new ScrollingMovementMethod());

        ScrollView scroll = new ScrollView(this);
        scroll.addView(body, new ScrollView.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));

        LinearLayout box = new LinearLayout(this);
        box.setOrientation(LinearLayout.VERTICAL);
        box.addView(scroll, new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, dp(360)));

        new AlertDialog.Builder(this)
                .setTitle(title)
                .setView(box)
                .setPositiveButton("关闭", null)
                .show();
    }

    // ---------------------------------------------------------------------
    // 设置
    // ---------------------------------------------------------------------

    private void showSettings() {
        if (busy.get()) {
            toast("正在执行操作，请稍候");
            return;
        }

        LinearLayout box = new LinearLayout(this);
        box.setOrientation(LinearLayout.VERTICAL);
        box.setPadding(dp(20), dp(8), dp(20), dp(8));

        final EditText portEt = newEdit(prefs.getString(KEY_PORT, DEF_PORT),
                InputType.TYPE_CLASS_TEXT);
        final EditText cameraEt = newEdit(prefs.getString(KEY_CAMERA, DEF_CAMERA),
                InputType.TYPE_CLASS_TEXT);
        final EditText httpEt = newEdit(prefs.getString(KEY_HTTP_PORT, DEF_HTTP_PORT),
                InputType.TYPE_CLASS_NUMBER);

        box.addView(fieldLabel("port（串口/地址）"));
        box.addView(portEt);
        box.addView(fieldLabel("camera（uvc / 0 / MJPEG URL；留空=不开视觉）"));
        box.addView(cameraEt);
        box.addView(fieldLabel("http-port（默认 8000）"));
        box.addView(httpEt);

        TextView help = new TextView(this);
        help.setText("实车：先开 BT 桥，port=socket://127.0.0.1:9000，camera=uvc。\n"
                + "无车：主界面点「无车演示」，固定 port=sim，不传 --camera。\n"
                + "设置里的 port/camera 只影响「启动实车」按钮。\n"
                + "如果服务正在运行，改完先停止再启动。");
        help.setTextSize(TypedValue.COMPLEX_UNIT_SP, 12);
        help.setTextColor(mutedColor);
        help.setPadding(0, dp(10), 0, dp(4));
        box.addView(help);

        LinearLayout presetRow = new LinearLayout(this);
        presetRow.setOrientation(LinearLayout.HORIZONTAL);
        Button realPreset = makeButton("填实车预设", 12, 40);
        Button simPreset = makeButton("填无车预设", 12, 40);
        realPreset.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                portEt.setText(DEF_PORT);
                cameraEt.setText(DEF_CAMERA);
                httpEt.setText(DEF_HTTP_PORT);
            }
        });
        simPreset.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                portEt.setText("sim");
                cameraEt.setText("");
                httpEt.setText(DEF_HTTP_PORT);
            }
        });
        LinearLayout.LayoutParams presetLp = new LinearLayout.LayoutParams(0, dp(40), 1f);
        presetLp.setMargins(dp(3), 0, dp(3), 0);
        presetRow.addView(realPreset, presetLp);
        LinearLayout.LayoutParams presetLp2 = new LinearLayout.LayoutParams(0, dp(40), 1f);
        presetLp2.setMargins(dp(3), 0, dp(3), 0);
        presetRow.addView(simPreset, presetLp2);
        box.addView(presetRow);

        ScrollView scroll = new ScrollView(this);
        scroll.addView(box);

        final AlertDialog dialog = new AlertDialog.Builder(this)
                .setTitle("设置")
                .setView(scroll)
                .setPositiveButton("保存", null)
                .setNegativeButton("取消", null)
                .create();

        dialog.setOnShowListener(new DialogInterface.OnShowListener() {
            @Override
            public void onShow(DialogInterface d) {
                dialog.getButton(AlertDialog.BUTTON_POSITIVE).setOnClickListener(new View.OnClickListener() {
                    @Override
                    public void onClick(View v) {
                        String port = portEt.getText().toString().trim();
                        String camera = cameraEt.getText().toString().trim();
                        String http = httpEt.getText().toString().trim();
                        String error = validateSettings(port, camera, http);
                        if (error != null) {
                            toast(error);
                            return;
                        }
                        prefs.edit()
                                .putString(KEY_PORT, port)
                                .putString(KEY_CAMERA, camera)
                                .putString(KEY_HTTP_PORT, http)
                                .apply();
                        dialog.dismiss();
                        updateConfigUi();
                        updateNetworkUi();
                        toast("设置已保存；若服务在运行，请先停止再启动");
                        if (!busy.get() && !checking.get()) {
                            refreshPortOnly();
                        }
                    }
                });
            }
        });
        dialog.show();
    }

    private EditText newEdit(String text, int inputType) {
        EditText et = new EditText(this);
        et.setText(text);
        et.setSingleLine(true);
        et.setInputType(inputType);
        et.setTextSize(TypedValue.COMPLEX_UNIT_SP, 15);
        et.setSelectAllOnFocus(true);
        return et;
    }

    private TextView fieldLabel(String text) {
        TextView tv = new TextView(this);
        tv.setText(text);
        tv.setTextSize(TypedValue.COMPLEX_UNIT_SP, 12);
        tv.setTextColor(mutedColor);
        tv.setPadding(0, dp(10), 0, 0);
        return tv;
    }

    private String validateSettings(String port, String camera, String http) {
        if (port.isEmpty()) {
            return "port 不能为空";
        }
        if (port.length() > 200 || camera.length() > 500) {
            return "port / camera 太长";
        }
        if (hasLineBreak(port) || hasLineBreak(camera)) {
            return "port / camera 不能包含换行";
        }
        try {
            int hp = Integer.parseInt(http);
            if (hp < 1 || hp > 65535) {
                return "http-port 范围是 1-65535";
            }
        } catch (NumberFormatException e) {
            return "http-port 必须是数字";
        }
        return null;
    }

    private void updateConfigUi() {
        String port = prefs.getString(KEY_PORT, DEF_PORT).trim();
        String camera = prefs.getString(KEY_CAMERA, DEF_CAMERA).trim();
        configView.setText("实车：port=" + port + "  camera=" + (camera.isEmpty() ? "（空，不传）" : camera)
                + "\n无车：port=sim  camera=（不传 --camera）"
                + "\nhttp-port=" + httpPort() + "   （点这里打开设置）");
    }

    // ---------------------------------------------------------------------
    // Wi-Fi IP
    // ---------------------------------------------------------------------

    private void updateNetworkUi() {
        if (networkView == null) {
            return;
        }
        String ip = findWifiIp();
        int hp = httpPort();
        if (ip == null) {
            networkView.setText("Wi-Fi：未连接 / 没有 IPv4\n"
                    + "本机考核页： " + baseUrl(hp) + "/demo\n"
                    + "笔记本访问：手机和电脑连同一个 Wi-Fi 后可用");
        } else {
            networkView.setText("手机 Wi-Fi IP： " + ip + "\n"
                    + "笔记本打开：\nhttp://" + ip + ":" + hp + "/demo\n"
                    + "本机考核页： " + baseUrl(hp) + "/demo");
        }
    }

    /**
     * 取一个非 loopback 的 IPv4，优先 wlan 接口（手机给笔记本用的就是它）。
     * 不需要任何额外权限。
     */
    private String findWifiIp() {
        String fallback = null;
        try {
            Enumeration<NetworkInterface> nis = NetworkInterface.getNetworkInterfaces();
            if (nis == null) {
                return null;
            }
            List<NetworkInterface> list = Collections.list(nis);
            for (NetworkInterface ni : list) {
                if (!ni.isUp() || ni.isLoopback()) {
                    continue;
                }
                String ip = ipv4Of(ni);
                if (ip == null) {
                    continue;
                }
                if (ni.getName().startsWith("wlan")) {
                    return ip;
                }
                if (fallback == null) {
                    fallback = ip;
                }
            }
        } catch (Exception ignored) {
            // 某些系统在权限/网络切换时会抛 SocketException，忽略即可
        }
        return fallback;
    }

    private String ipv4Of(NetworkInterface ni) {
        for (InterfaceAddress ia : ni.getInterfaceAddresses()) {
            InetAddress addr = ia.getAddress();
            if (addr instanceof Inet4Address && !addr.isLoopbackAddress()
                    && !addr.isLinkLocalAddress()) {
                return addr.getHostAddress();
            }
        }
        return null;
    }

    // ---------------------------------------------------------------------
    // 小工具
    // ---------------------------------------------------------------------

    private static boolean hasLineBreak(String s) {
        return s.indexOf('\n') >= 0 || s.indexOf('\r') >= 0;
    }

    private static String firstLine(String s) {
        if (s == null) {
            return "";
        }
        int i = s.indexOf('\n');
        String line = i >= 0 ? s.substring(0, i) : s;
        return line.length() > 120 ? line.substring(0, 120) : line;
    }

    private static String limit(String s, int max) {
        if (s == null) {
            return "";
        }
        return s.length() <= max ? s : s.substring(0, max) + "…";
    }
}
