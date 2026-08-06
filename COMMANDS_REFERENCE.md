## 🔧 Quick Reference - PlatformIO Commands

### ✅ Installed Libraries
```
✓ NimBLE-Arduino @ 1.4.3       - Bluetooth Low Energy
✓ TFT_eSPI @ 2.5.43            - TFT Display library  
✓ XPT2046_Touchscreen @ 1.4.0  - Touch screen library
```

### 📋 Useful Commands

#### **Build Project**
```powershell
C:\Python313\python.exe -m platformio run
```

#### **Upload to ESP32** (after connecting USB)
```powershell
C:\Python313\python.exe -m platformio run --target upload
```

#### **Monitor Serial Output**
```powershell
C:\Python313\python.exe -m platformio device monitor --baud 115200
```

#### **Clean Build**
```powershell
C:\Python313\python.exe -m platformio run --target clean
```

#### **List All Libraries**
```powershell
Set-Location "d:\project ESP32\bms display"
C:\Python313\python.exe -m platformio lib list
```

#### **Update Libraries**
```powershell
Set-Location "d:\project ESP32\bms display"
C:\Python313\python.exe -m platformio pkg install
```

---

### 📂 Important Paths

| Path | Purpose |
|------|---------|
| `d:\project ESP32\bms display\.pio\libdeps\esp32dev\` | Project libraries |
| `C:\Users\ASAKU\.platformio\packages\` | PlatformIO packages |
| `.vscode\c_cpp_properties.json` | IntelliSense config |
| `platformio.ini` | Project configuration |

---

### ✨ VS Code Shortcuts

| Command | Shortcut |
|---------|----------|
| Reload Window | Ctrl+Shift+P → "Reload Window" |
| Rescan Solution | Ctrl+Shift+P → "C/C++: Rescan Solution" |
| Jump to Definition | Ctrl+Click on symbol |
| Go to File | Ctrl+P |
| Go to Definition | F12 |

---

### 🚨 Troubleshooting

**Problem:** Still seeing "cannot open source file" errors

**Solution 1:** Restart VS Code
```
Ctrl+Shift+P → Reload Window
```

**Solution 2:** Clear IntelliSense cache
```powershell
Remove-Item "d:\project ESP32\bms display\.vscode\.browse.c_cpp_db" -Force -ErrorAction SilentlyContinue
```

**Solution 3:** Rescan Solution
```
Ctrl+Shift+P → C/C++: Rescan Solution
```

**Solution 4:** Rebuild everything
```powershell
Set-Location "d:\project ESP32\bms display"
Remove-Item ".\.pio" -Recurse -Force
C:\Python313\python.exe -m platformio run
```

---

**Last Updated:** 2026-07-21
