# Tank Monitor IoT System
## Subscription Model Architecture

**Version:** 3.0.0 | **Date:** August 2025

---

## 🏗️ System Architecture

### Core Components

```
┌─────────────┐    ┌─────────────┐    ┌─────────────┐
│   ESP32     │    │  FIREBASE   │    │   USERS     │
│  DEVICES    │◄──►│  DATABASE   │◄──►│ DASHBOARDS  │
└─────────────┘    └─────────────┘    └─────────────┘
      │                    │                    │
      │                    │                    │
┌─────────────┐    ┌─────────────┐    ┌─────────────┐
│ TM_ABC123   │    │ deviceCatalog│    │   User1     │
│ TM_DEF456   │    │   devices    │    │   User2     │
│ TM_GHI789   │    │    users     │    │   User3     │
└─────────────┘    └─────────────┘    └─────────────┘
```

### Database Structure

```
FIREBASE DATABASE
│
├── deviceCatalog/
│   └── TM_ABC123/
│       ├── isActive: true
│       ├── deviceType: "tank_monitor"  
│       └── _adminFields: {...}
│
├── devices/ (SHARED POOL)
│   └── TM_ABC123/
│       ├── data/
│       │   ├── waterLevel: 85.3
│       │   ├── timestamp: 1634567890
│       │   └── deviceId: "TM_ABC123"
│       ├── controls/
│       │   ├── ledControl: false
│       │   └── ledStatus: false
│       ├── info/
│       │   ├── deviceName: "Tank Monitor"
│       │   └── totalSubscribers: 3
│       └── subscribers/
│           ├── user1: {subscribedAt: 1634567890}
│           ├── user2: {subscribedAt: 1634567891}
│           └── user3: {subscribedAt: 1634567892}
│
└── users/
    ├── user1/subscriptions/TM_ABC123: {...}
    ├── user2/subscriptions/TM_ABC123: {...}
    └── user3/subscriptions/TM_ABC123: {...}
```

---

## 📋 Device Registration Flow

```
ADMIN REGISTERS DEVICE

┌─────────────┐   serial   ┌─────────────┐
│    ESP32    │◄────────►►│ Admin Panel │
│  TM_ABC123  │   "ADMIN"  │             │
└─────────────┘            └─────────────┘
                                  │
                                  ▼
                           ┌─────────────┐
                           │  FIREBASE   │
                           │  DATABASE   │
                           └─────────────┘
                                  │
                                  ▼
                           ┌─────────────┐
                           │  QR CODE    │
                           │  GENERATOR  │
                           │ TM_ABC123   │
                           └─────────────┘

Steps:
1. Connect ESP32 → Admin Panel
2. Get device info (MAC, IP, status)
3. Register in deviceCatalog + create device pool
4. Generate QR code for subscription
```

---

## 👥 User Subscription Flow

```
USER SUBSCRIBES TO DEVICE

┌─────────────┐            ┌─────────────┐
│   USER 1    │    Scan    │ DASHBOARD   │
│             │ QR/Enter   │             │
│     📱      │   Code     │     📱      │
└─────────────┘            └─────────────┘
                                  │
                                  ▼
                           ┌─────────────┐
                           │  VALIDATE   │
                           │   DEVICE    │
                           │   EXISTS    │
                           └─────────────┘
                                  │
                                  ▼
                           ┌─────────────┐
                           │   CREATE    │
                           │SUBSCRIPTION │
                           │             │
                           └─────────────┘

Multiple Users Example:
User1 ──┐
User2 ──┼──► TM_ABC123 ──► All see same data
User3 ──┘                   All can control
```

---

## 📊 Data Flow

### ESP32 → Firebase → Users

```
ESP32 SENDS DATA EVERY 5 SECONDS

┌─────────────┐
│   ESP32     │  Water: 85.3%
│  TM_ABC123  │  Time: 10:00:15
│             │  Status: Online
└─────────────┘
      │
      ▼ (Fixed Path)
┌─────────────┐
│  FIREBASE   │ /devices/TM_ABC123/data/
│  DATABASE   │ ├── waterLevel: 85.3
│             │ ├── timestamp: 1634567890  
│             │ └── deviceId: TM_ABC123
└─────────────┘
      │
      ├──────────┬──────────┐
      ▼          ▼          ▼
┌─────────┐ ┌─────────┐ ┌─────────┐
│ USER 1  │ │ USER 2  │ │ USER 3  │
│Dashboard│ │Dashboard│ │Dashboard│
│ 85.3%   │ │ 85.3%   │ │ 85.3%   │
│ Online  │ │ Online  │ │ Online  │
└─────────┘ └─────────┘ └─────────┘

Real-time listeners on shared path
```

---

## 🎮 Control Flow - "Last Command Wins"

```
MULTIPLE USERS CONTROL SAME DEVICE

Time: 10:00:05
┌─────────┐         ┌─────────────┐         ┌─────────┐
│ USER 1  │  LED ON │  FIREBASE   │  Read   │ ESP32   │
│  Click  │────────►│/TM_ABC123/  │────────►│ LED ON  │
│ [ON]    │         │controls/    │         │   💡    │
└─────────┘         │ledControl:  │         └─────────┘
                    │true         │
                    └─────────────┘

Time: 10:00:06 (1 second later)
┌─────────┐         ┌─────────────┐         ┌─────────┐
│ USER 2  │ LED OFF │  FIREBASE   │  Read   │ ESP32   │
│  Click  │────────►│/TM_ABC123/  │────────►│ LED OFF │
│ [OFF]   │         │controls/    │         │   ⚫    │
└─────────┘         │ledControl:  │         └─────────┘
                    │false ⚡WINS │

All users see updated status:
┌─────────┐ ┌─────────┐ ┌─────────┐
│ USER 1  │ │ USER 2  │ │ USER 3  │
│ LED OFF │ │ LED OFF │ │ LED OFF │
│(Updated)│ │(My cmd) │ │(Updated)│
└─────────┘ └─────────┘ └─────────┘
```

---

## 🔄 Subscription Management

### Subscribe Process
```
┌─────────┐    QR Code    ┌─────────────┐    Add to DB    ┌─────────────┐
│  USER   │──TM_ABC123───►│ DASHBOARD   │────────────────►│  FIREBASE   │
│   📱    │               │             │                 │             │
└─────────┘               └─────────────┘                 │ devices/    │
                                                          │ TM_ABC123/  │
                                                          │ subscribers/│
                                                          │ └─userX ✅  │
                                                          │             │
                                                          │ users/userX/│
                                                          │ subscription│
                                                          │ └─TM_ABC123 │
                                                          └─────────────┘
```

### Unsubscribe Process
```
┌─────────┐  Unsubscribe  ┌─────────────┐   Remove from   ┌─────────────┐
│  USER   │──────────────►│ DASHBOARD   │────────────────►│  FIREBASE   │
│   📱    │               │             │                 │             │
└─────────┘               └─────────────┘                 │ Remove user │
                                                          │ from device │
                                                          │ subscribers │
                                                          │             │
                                                          │ ⚠️ Device   │
                                                          │ data stays  │
                                                          │ for others  │
                                                          └─────────────┘
```

---

## ⚖️ Model Comparison

| Aspect | Old Model | New Model |
|--------|-----------|-----------|
| **Access** | ❌ One owner | ✅ Multiple subscribers |
| **ESP32** | ❌ Complex ownership logic | ✅ Fixed paths only |
| **Sharing** | ❌ Transfer needed | ✅ Natural sharing |
| **Data** | ❌ User-specific paths | ✅ Shared device pool |
| **Conflicts** | ❌ Permission errors | ✅ Last command wins |
| **Removal** | ❌ Ghost devices | ✅ No ghosts |

---

## 🔧 ESP32 Simplified Logic

### Old Complex Logic
```
┌─────────────────┐
│ ESP32 Device    │
│                 │
│ 1. Check owner  │
│ 2. Find user    │
│ 3. Send to:     │
│    users/X/     │
│    devices/Y    │
│ 4. Handle       │
│    ownership    │
│    changes      │
│                 │
│ ❌ COMPLEX      │
└─────────────────┘
```

### New Simple Logic
```
┌─────────────────┐
│ ESP32 Device    │
│                 │
│ 1. Send data:   │
│    devices/     │
│    MY_ID/data   │
│                 │
│ 2. Read control:│
│    devices/     │
│    MY_ID/control│
│                 │
│ ✅ SIMPLE       │
└─────────────────┘
```

---

## 🎯 Key Benefits

### 🔧 Technical Benefits
- **ESP32**: Ultra-simple firmware, fixed paths, no user tracking
- **Database**: Clean structure, shared resources, no duplication
- **Conflicts**: Automatic resolution, no complex permissions

### 👥 User Benefits  
- **Sharing**: Natural family/team access
- **Setup**: QR code subscription
- **Management**: Subscribe/unsubscribe anytime
- **Experience**: Real-time collaboration

### 🏗️ System Benefits
- **Scalability**: Unlimited subscribers per device
- **Reliability**: No ghost devices, persistent data
- **Maintenance**: Simplified troubleshooting
- **Architecture**: Clean separation of concerns

---

## 📝 Implementation Summary

```
IMPLEMENTATION STEPS

┌─────────────────┐
│ 1. ESP32        │──► Fixed paths: /devices/DEVICE_ID/*
│    Firmware     │
└─────────────────┘

┌─────────────────┐
│ 2. Database     │──► Three collections: catalog, devices, users
│    Structure    │
└─────────────────┘

┌─────────────────┐
│ 3. Admin Panel  │──► Register devices, generate QR codes
│                 │
└─────────────────┘

┌─────────────────┐
│ 4. User         │──► Subscribe to devices, real-time data
│    Dashboard    │
└─────────────────┘
```

---

## 🏁 Conclusion

The Subscription Model transforms device ownership into device sharing:

**Before:** `Device → Owner (1:1)`
**After:** `Device → Subscribers (1:N)`

This creates a **natural, scalable, and robust IoT architecture** perfect for family and team environments.

### Core Achievement
✅ **Complexity → Simplicity**  
✅ **Ownership → Subscription**  
✅ **Individual → Collaborative**

---

**Document Version:** 3.0.0 | **Tank Monitor IoT System** | **August 2025**