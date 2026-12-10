package com.robot.hostdemo;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.util.concurrent.TimeUnit;

/**
 * 通过 Magisk 的 su 执行 root 命令。
 *
 * 所有方法都会阻塞调用线程，必须在后台线程使用；su 首次执行时 Magisk 会弹授权窗口，
 * 所以超时时间要留够用户点「允许」的时间。
 */
final class Shell {

    private Shell() {
    }

    /** 一条 root 命令的执行结果。 */
    static final class Result {
        /** 进程是否在超时前结束。 */
        final boolean finished;
        /** 是否等待超时（此时进程已被强制结束）。 */
        final boolean timedOut;
        /** 进程退出码；超时或启动失败时为 -1。 */
        final int exitCode;
        /** stdout + stderr（已合并）。 */
        final String output;
        /** ProcessBuilder 层面的错误，例如找不到 su。 */
        final String error;

        Result(boolean finished, boolean timedOut, int exitCode, String output, String error) {
            this.finished = finished;
            this.timedOut = timedOut;
            this.exitCode = exitCode;
            this.output = output == null ? "" : output;
            this.error = error;
        }

        /** Magisk su 的 id 输出形如 uid=0(root) gid=0(root) ...。 */
        boolean isRoot() {
            return finished && (output.contains("uid=0(") || output.startsWith("uid=0 "));
        }

        boolean ok() {
            return finished && exitCode == 0;
        }
    }

    /**
     * 执行 su -c command，并在 timeoutSeconds 秒后强制结束。
     *
     * @param command        交给 su 的 shell 命令字符串
     * @param timeoutSeconds 等待秒数，至少 1 秒
     * @return 执行结果，不会抛出异常
     */
    static Result su(String command, int timeoutSeconds) {
        return su(command, timeoutSeconds, true);
    }

    /**
     * 同上，但可以指定超时后是否强制结束 su 进程。
     *
     * 等 Magisk 授权弹窗时不能杀 su：用户还没点「允许」就杀掉客户端，
     * Magisk 会把这次请求当作拒绝并记进数据库，之后必须手动去 Magisk 改回来。
     * 其它已经拿到 root 的命令（pkill/tail 等）仍应强制结束，避免后台线程挂住。
     *
     * @param command        交给 su 的 shell 命令字符串
     * @param timeoutSeconds 等待秒数，至少 1 秒
     * @param killOnTimeout  超时后是否 destroyForcibly
     * @return 执行结果，不会抛出异常
     */
    static Result su(String command, int timeoutSeconds, boolean killOnTimeout) {
        Process process = null;
        Thread reader = null;
        final StringBuilder output = new StringBuilder();
        try {
            ProcessBuilder pb = new ProcessBuilder("su", "-c", command);
            pb.redirectErrorStream(true);
            process = pb.start();

            final Process proc = process;
            reader = new Thread(new Runnable() {
                @Override
                public void run() {
                    BufferedReader br = null;
                    try {
                        br = new BufferedReader(new InputStreamReader(proc.getInputStream(), "UTF-8"));
                        String line;
                        while ((line = br.readLine()) != null) {
                            synchronized (output) {
                                output.append(line).append('\n');
                            }
                        }
                    } catch (IOException ignored) {
                        // 进程被结束或流被关闭时正常发生
                    } finally {
                        if (br != null) {
                            try {
                                br.close();
                            } catch (IOException ignored) {
                            }
                        }
                    }
                }
            }, "su-output");
            reader.setDaemon(true);
            reader.start();

            boolean done = process.waitFor(Math.max(1, timeoutSeconds), TimeUnit.SECONDS);
            if (!done && killOnTimeout) {
                process.destroyForcibly();
                process.waitFor(1, TimeUnit.SECONDS);
            }
            reader.join(1000);

            String text;
            synchronized (output) {
                text = output.toString().trim();
            }
            int code = -1;
            if (done) {
                try {
                    code = process.exitValue();
                } catch (IllegalThreadStateException ignored) {
                }
            }
            return new Result(done, !done, code, text, null);
        } catch (Exception e) {
            if (process != null) {
                process.destroy();
            }
            if (reader != null) {
                reader.interrupt();
            }
            String message = e.getMessage();
            if (message == null || message.isEmpty()) {
                message = e.getClass().getSimpleName();
            }
            return new Result(false, false, -1, "", message);
        }
    }

    /**
     * 把参数安全地包进单引号，供 sh 还原。
     * 例如 socket://127.0.0.1:9000 里的冒号不会被视为命令分隔符。
     *
     * @param value 原始参数
     * @return 'value'；内部的单引号会转义为 '\'' 形式
     */
    static String quote(String value) {
        String s = value == null ? "" : value;
        return "'" + s.replace("'", "'\\''") + "'";
    }
}
