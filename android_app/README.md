# Wheelchair Monitor – Android caregiver app

A simple Android app (Kotlin) that shows the wheelchair's live status over Wi-Fi.
It **only reads** data from the ESP32 (`http://<IP>/status`). It can never drive the chair.

It shows: connection state, alerts (E-STOP, obstacle, sensor error, connection lost, with vibration),
motion, speed, front and rear distances, voice state, and the GPS position with an "Open in Google Maps" button.

The phone and the wheelchair must be on the **same Wi-Fi** (or the phone joins the chair's own
`Wheelchair-ESP32` network and uses IP `192.168.4.1`).

## Create the project (Android Studio)

1. **File → New → New Project → "Empty Views Activity"** (not "Empty Activity", which is Compose).
2. Settings:
   - Name: `Wheelchair Monitor`
   - Package name: **`com.liu.wheelchair`** (if you use another one, change the first line of `MainActivity.kt` to match)
   - Language: **Kotlin**
   - Minimum SDK: **API 24**
   - Build configuration language: Kotlin DSL (default)
3. Click **Finish** and wait for Gradle to finish syncing.

## Copy in the 3 files

| File in this folder | Where it goes in the Android Studio project |
|---|---|
| `MainActivity.kt` | `app/src/main/java/com/liu/wheelchair/MainActivity.kt` (replace everything) |
| `activity_main.xml` | `app/src/main/res/layout/activity_main.xml` (replace everything) |
| `AndroidManifest` changes below | `app/src/main/AndroidManifest.xml` |

### AndroidManifest.xml – add 3 lines

Add the two `<uses-permission>` lines just above `<application`, and add
`android:usesCleartextTraffic="true"` inside the `<application` tag (the ESP32 uses http, not https):

```xml
<manifest xmlns:android="http://schemas.android.com/apk/res/android"
    xmlns:tools="http://schemas.android.com/tools">

    <uses-permission android:name="android.permission.INTERNET" />
    <uses-permission android:name="android.permission.VIBRATE" />

    <application
        android:usesCleartextTraffic="true"
        android:allowBackup="true"
        ...(keep all the other lines that were already there)...
```

Without `usesCleartextTraffic="true"`, Android blocks `http://` and the app always shows "connection lost".

## Run

1. Connect your phone with USB (Developer options → USB debugging on), or use an emulator.
   An emulator cannot reach the ESP32 on your Wi-Fi, so use the **real phone** to test.
2. Press **Run ▶**.
3. Type the IP shown on the wheelchair screen (top right, e.g. `192.168.10.121`) and tap **Connect**.
4. The bar turns green (**CONNECTED**) and the values update every second.

## Notes

- The app updates only while it is open on screen (saves battery).
- The IP can change when the router restarts. Check the chair screen and type the new one.
- Remote monitoring from anywhere (not only on the same Wi-Fi) needs a cloud service such as Firebase.
  That is the next step in the proposal.
