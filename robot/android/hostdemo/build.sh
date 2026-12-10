#!/bin/bash
# 不依赖 Gradle：aapt2 / d8 / zipalign / apksigner 直接出 APK。
# 参考 robot/android/btbridge/build.sh，保持同样的构建方式。
set -e

cd "$(dirname "$0")"

SDK="${ANDROID_SDK:-${LOCALAPPDATA:-$USERPROFILE/AppData/Local}/Android/Sdk}"
# Git Bash / MSYS 里 LOCALAPPDATA 可能带反斜杠，统一成正斜杠
SDK="${SDK//\\//}"
BT="$(ls -d "$SDK"/build-tools/* 2>/dev/null | sort -V | tail -1)"
JAR="$(ls -d "$SDK"/platforms/*/android.jar 2>/dev/null | sort -V | tail -1)"
OUT=build
JAVAC="${JAVAC:-javac}"

echo "build-tools : $BT"
echo "android.jar : $JAR"
[ -x "$BT/d8" ] || { echo "找不到 d8，检查 ANDROID_SDK"; exit 1; }
[ -f "$JAR" ]  || { echo "找不到 android.jar"; exit 1; }
command -v "$JAVAC" >/dev/null 2>&1 || { echo "找不到 javac，请把 JDK 加进 PATH"; exit 1; }

rm -rf "$OUT"
mkdir -p "$OUT/classes" "$OUT/dex"

echo "== 1) 编译 Java =="
# JDK 25 仍支持 --release 8；如果将来不支持，则退回 btbridge 的 -source/-target
if ! "$JAVAC" --release 8 -encoding UTF-8 -classpath "$JAR" -d "$OUT/classes" \
        $(find src -name '*.java') 2>"$OUT/javac.err"; then
    echo "  --release 8 失败，改用 -source 8 -target 8 + bootclasspath"
    cat "$OUT/javac.err"
    "$JAVAC" -source 8 -target 8 -bootclasspath "$JAR" -classpath "$JAR" \
        -encoding UTF-8 -d "$OUT/classes" $(find src -name '*.java')
fi
find "$OUT/classes" -name '*.class' | wc -l | xargs echo "  生成 class 数:"

echo "== 2) 转 dex =="
"$BT/d8" --lib "$JAR" --min-api 26 --output "$OUT/dex" \
    $(find "$OUT/classes" -name '*.class')

echo "== 3) 打包 Manifest =="
"$BT/aapt2" link -o "$OUT/base.apk" -I "$JAR" \
    --manifest AndroidManifest.xml \
    --min-sdk-version 26 --target-sdk-version 33 \
    --version-code 1 --version-name 1.0

echo "== 4) 把 classes.dex 塞进 APK =="
PYTHON="${PYTHON:-python}"
command -v "$PYTHON" >/dev/null 2>&1 || PYTHON=python3
"$PYTHON" - "$OUT/base.apk" "$OUT/dex/classes.dex" <<'PY'
import sys, zipfile
apk, dex = sys.argv[1], sys.argv[2]
with zipfile.ZipFile(apk, 'a', zipfile.ZIP_DEFLATED) as z:
    z.write(dex, 'classes.dex')
print("  dex 已加入")
PY

echo "== 5) 对齐 =="
"$BT/zipalign" -f 4 "$OUT/base.apk" "$OUT/aligned.apk"

echo "== 6) 签名 =="
if [ ! -f debug.keystore ]; then
    echo "  没有 debug.keystore，生成一个"
    keytool -genkeypair -keystore debug.keystore -storepass android \
        -keypass android -alias androiddebugkey -keyalg RSA -validity 10000 \
        -dname "CN=Android Debug,O=Android,C=US" >/dev/null 2>&1
fi
"$BT/apksigner" sign --ks debug.keystore --ks-pass pass:android \
    --key-pass pass:android --out "$OUT/hostdemo.apk" "$OUT/aligned.apk"

echo "== 完成 =="
ls -lh "$OUT/hostdemo.apk"
echo "安装：adb install -r $(pwd)/$OUT/hostdemo.apk"
