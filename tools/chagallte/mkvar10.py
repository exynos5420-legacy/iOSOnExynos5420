#!/usr/bin/env python3
# mkvar10.py <var-mountpoint>: seed a fresh iOS 10 /var with the purplebuddy / activation bypass files
# (ported from n31/tools/build_ios10_rootfs.py) so SpringBoard reaches the Home screen without Setup.app.
import os, sys, plistlib, pwd
M = sys.argv[1]
B = plistlib.FMT_BINARY
def W(rel, data, mode=0o644):
    p = os.path.join(M, rel)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p, 'wb') as f: f.write(plistlib.dumps(data, fmt=B) if isinstance(data, dict) else data)
    os.chmod(p, mode)

mp = "mobile/Library/Preferences"
W(f"{mp}/com.apple.springboard.plist", {
    "SBAutoLockTime": -1, "SBDidShowReorderText": True, "SBDontLockAfterCrash": True,
    "SBFakeCarrier": "iPad", "SBDontLockEver": True})
W(f"{mp}/com.apple.Accessibility.plist", {"EnhancedBackgroundContrastEnabled": False, "ReduceMotionEnabled": False})
W(f"{mp}/com.apple.purplebuddy.plist", {
    "SetupDone": True, "SetupFinishedAllSteps": True, "RestoreChoice": True, "PBTCPresented": True,
    "PBDiagnosticsPresented": True, "WiFiPresented": True, "Language": "en", "Locale": "en_US",
    "AppleIDPB6Presented": True, "AssistantPresented": True, "PasscodePresented": True,
    "SetupState": "SetupUsingAssistant", "AppleIDForceUpgrade": False, "SetupVersion": 10})
W(f"{mp}/com.apple.purplebuddy.notbackedup.plist", {
    "LocationServices4Presented": True, "CloudConfigPresented": True,
    "ShouldRunKeychainSyncMiniBuddy": False, "ShouldRunMesaMiniBuddy": False})
loc = {"LocationServicesEnabledIn8.0": 0, "LocationServicesEnabledIn9.0": 0, "LocationServicesEnabledIn10.0": 0}
W(f"{mp}/com.apple.locationd.plist", loc)
W(f"{mp}/com.apple.locationd.notbackedup.plist", loc)
W(f"{mp}/com.apple.mobile.user_preferences.plist", {"UserSetLanguage": True, "UserSetLocale": True})
W("mobile/Library/ConfigurationProfiles/CloudConfigurationDetails.plist", {
    "AllowPairing": True, "CloudConfigurationUIComplete": True, "ConfigurationWasApplied": True,
    "IsSupervised": False, "SkipSetup": ["WiFi","Location","Restore","AppleID","TOS","Passcode","Siri",
        "Diagnostics","TouchID","DisplayTone","Privacy","Android","Payment","Zoom","OnBoarding",
        "WatchMigration","HomeButtonSensitivity","iMessageAndFaceTime"]})
W("root/Library/Lockdown/data_ark.plist", {
    "-ActivationState": "Activated", "-ActivationStateAcknowledged": True, "-BrickState": False,
    "-DeviceName": "iPad", "-HardwareModel": "P101AP", "-ProductType": "iPad3,4",
    "-ProductVersion": "10.3.4", "-BuildVersion": "14G61", "-DeviceClass": "iPad", "-HasSiDP": False,
    "-PasswordProtected": False, "-TimeIntervalSince1970": 1795400000.0,
    "-UniqueDeviceID": "0000000000000000000000000000000000003107",
    "-WiFiAddress": "00:1e:c2:31:07:02", "-BluetoothAddress": "00:1e:c2:31:07:01"})
os.makedirs(os.path.join(M, "root/Library/Lockdown/activation_records"), exist_ok=True)
# chown var/mobile tree to mobile (uid 501); lockdown to root
try: muid = 501
except: muid = 501
for base, uid in (("mobile", 501), ("root", 0)):
    for dp, dns, fns in os.walk(os.path.join(M, base)):
        os.chown(dp, uid, uid)
        for fn in fns: os.chown(os.path.join(dp, fn), uid, uid)
print("seeded purplebuddy/activation bypass into", M)
