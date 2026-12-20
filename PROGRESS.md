# 進度筆記（2026-12-21 04:47，週額度重置前收尾）

## 本次完成
- Gradle wrapper 升到 9.5.0，並補上 gradlew / gradlew.bat / gradle-wrapper.jar
- 加 JVM 單元測試依賴 `junit:junit:4.13.2`，以及 4 個測試檔：
  `app/src/test/java/com/fusiongnss/{fusion/GeoTest,MatTest,UkfTest,nmea/NmeaEncoderTest}.kt`
- 比對 testfiles 兩份 NMEA（報告在 testfiles/compare_report.md，testfiles 不進 git）

## 未完成／未驗證
- **還沒驗證 9.5.0 能 build**：app/build 裡的 APK 是 2026-06-12 的舊檔
- **還沒跑測試**：測試檔是 agent 被中途停掉前寫的，可能編譯不過或斷言有錯。
  下一步先跑 `./gradlew assembleDebug testDebugUnitTest`
- NMEA 比對用的是 2026-06-12 07:17 錄的 log，早於修漂移／跳點的 commit caa657a（09:32）。
  舊 log 顯示：靜止時位置散佈 p95 5.3 m（原始 1.3 m），最大跳點 63.6 m，航向比原始穩。
  要錄一份新 log 重比，才知道 caa657a 有沒有效
