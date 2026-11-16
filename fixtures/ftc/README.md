# FTC compile fixture

The fixture fetches the exact [Road Runner quickstart revision](https://github.com/acmerobotics/road-runner-quickstart/tree/6e63a7792e9bb6958798bf46fc03d84765b50c51) recorded in [pin.json](pin.json) into a temporary checkout, copies the generated Java sources, and runs the actual Android Gradle Java compilation task. It verifies that all generated classes were emitted, including the tracking-wheel math helper when present. The export directory and any existing FTC project stay untouched.

Install a JDK suitable for Android Gradle Plugin 8.7 and Gradle 8.9. The verification environment uses JDK 21.0.2, and the quickstart compiles Java 8 source. Install the pinned Android SDK packages with the Android SDK command-line tools and accept their licenses.

```sh
sdkmanager "platforms;android-30" "build-tools;34.0.0" "platform-tools"
export ANDROID_HOME=/absolute/path/to/android-sdk
node fixtures/ftc/check.mjs /absolute/path/to/exported-bundle
```

The command needs Git and network access for the upstream checkout and Gradle dependencies. Set `JAVA_HOME` if your default Java is outside the Gradle 8.9 range. Gradle caches can be redirected with `GRADLE_USER_HOME` when needed. The fixture requires no device or deployment.
