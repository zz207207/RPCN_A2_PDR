# Driver source excerpts (BSD-3, Xsens Technologies B.V.), tag 0.2021.4, commit a9f840bf42985e32b27c7bf9df4158ab0444bfab
Repository: https://github.com/nobleo/xsens_mti_driver (read locally; not vendored here).

src/messagepublishers/imupublisher.h
```
 86        bool gyro_available = packet.containsCalibratedGyroscopeData();
 87        bool accel_available = packet.containsCalibratedAcceleration();
103            XsVector g = packet.calibratedGyroscopeData();
104            gyro.x = g[0];  (y, z likewise)
112            XsVector a = packet.calibratedAcceleration();   // -> accel -> msg.linear_acceleration (line 150)
123            msg.header.stamp = timestamp;
```
src/xdacallback.cpp
```
 68  ros::Time now = ros::Time::now();
 79  m_buffer.push_back(RosXsDataPacket(now, *packet));
```
src/messagepublishers/timereferencepublisher.h  (lines 59, 70, 72)
```
 t_fine = packet.sampleTimeFine();  ... msg.header.stamp = timestamp;  msg.time_ref = sample_time;
```
lib/xspublic/xstypes/xsdataidentifier.h
```
131  XDI_Acceleration     = 0x4020,  //!< Acceleration output in m/s2
132  XDI_FreeAcceleration = 0x4030,  //!< Free acceleration output in m/s2
152  XDI_RateOfTurn       = 0x8020,  //!< Rate of turn data in rad/sec
```
lib/xspublic/xstypes/xsdatapacket.cpp
```
845  XsVector* XsDataPacket_calibratedGyroscopeData(...)  { return genericGet<XsVector, XsVector3Variant>(thisPtr, returnVal, XDI_RateOfTurn); }
```
