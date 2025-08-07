using CoreDX.vJoy.Wrapper;
using OVRSharp;
using System.Numerics;
using System.Text;
using Valve.VR;

namespace ArcticPan
{
    internal class Program
    {
        public static Valve.VR.CVRSystem VRSys;
        private static TrackedDevicePose_t[] PosesLastFrame = new TrackedDevicePose_t[OpenVR.k_unMaxTrackedDeviceCount];
        private static uint trackerid = 0;
        private static ETrackedPropertyError lastError;
        private static EVRInputError lastInputError;
        private static Vector3 CalibratedRotation;
        private static bool calibrationdone = false;

        static void Main(string[] args)
        {

            Console.WriteLine("Waiting for VR");
            while (!OpenVR.IsHmdPresent()) 
            {
                Thread.Sleep(1);  
            }

            EVRInitError err = EVRInitError.None;
            OpenVR.Init(ref err, EVRApplicationType.VRApplication_Overlay);
            if (err != EVRInitError.None)
                return;
            Console.WriteLine("SteamVR init is OK.");

            VRSys = OpenVR.System;


            Console.WriteLine("Setting up vJoy");
            var mgr = VJoyControllerManager.GetManager();
            Console.WriteLine(mgr.DllVer);
            Console.WriteLine(mgr.DriverMatch);
            Console.WriteLine(mgr.DrvVer);
          
            var ctl = mgr.AcquireController(1);
            mgr.ResetAll();
   
            Console.WriteLine(ctl.HasRelinquished);
            Console.WriteLine(ctl.ButtonCount);
            Console.WriteLine(ctl.AxisMaxValue);
            
    
            Console.WriteLine("Looking for a tracker...");
            while (trackerid == 0)
            {
                for (uint i = 0; i < OpenVR.k_unMaxTrackedDeviceCount; i++)
                {
                    if (i == GetHMD() || i == GetLeftHand() || i == GetRightHand())
                        continue;
                    string a = "";
                    if ((a = GetTrackerSerialNumber((uint)i)) == "")
                        continue;
                    trackerid = i;
                    Console.WriteLine($"Found tracker {a}");
                    break;
                }
                Thread.Sleep(1);
            }


            while (true)
            {
                VRSys.GetDeviceToAbsoluteTrackingPose(ETrackingUniverseOrigin.TrackingUniverseStanding, 0, PosesLastFrame);
                var rot = GetTrackerRotation((int)trackerid);
                if (!calibrationdone)
                {
                    Console.WriteLine("Place the pan with the handle facing away from the screen, then press ENTER");
                    Console.ReadLine();
                    calibrationdone = true;
                    CalibratedRotation = rot;
                    
                }

                rot -= CalibratedRotation;

                Thread.Sleep(10);
                // Forward and back motion 
                var ry = 16384 + (((rot.Z * 2) / 1.5) * 16384);
                var ryi = (int)Math.Clamp(ry, 0, 32768);
                ctl.SetAxisRx(ryi);
                // Side to side motion
                var rz = (16384 - (((rot.Y * 2) / 1.5) * 16384));
                var rzi = (int)Math.Clamp(rz, 0, 32768);
                ctl.SetAxisZ(rzi);
     
                ctl.SetAxisX(16384);
                ctl.SetAxisY(16384);
                ctl.SetAxisRy(16384);
                ctl.SetAxisRz(16384);

            }
            Console.ReadLine();
     
        }
        internal static void QuaternionFromMatrix(HmdMatrix34_t m, ref HmdQuaternion_t q)
        {
            q.w = Math.Sqrt(1f + m.m0 + m.m5 + m.m10) / 2.0f; // Scalar
            q.x = (m.m9 - m.m6) / (4 * q.w);
            q.y = (m.m2 - m.m8) / (4 * q.w);
            q.z = (m.m4 - m.m1) / (4 * q.w);
        }
        public static string GetTrackerSerialNumber(uint tracker)
        {
            if (VRSys == null)
                return "";

            string rtn = null;
            if (tracker > OpenVR.k_unMaxTrackedDeviceCount || tracker == -1)
                return rtn;
            StringBuilder data = new StringBuilder();
            VRSys.GetStringTrackedDeviceProperty(tracker, ETrackedDeviceProperty.Prop_SerialNumber_String, data, 32, ref lastError);
            rtn = data.ToString();
            return rtn;
        }

        public static Vector3 RotationMatrixToYPR(HmdMatrix34_t m)
        {
            if (VRSys == null)
                return new Vector3(0);

            var v = new Vector3(0);
            HmdQuaternion_t q = new HmdQuaternion_t();
            QuaternionFromMatrix(m, ref q);

            double test = q.x * q.y + q.z * q.w;
            if (test > 0.499f)
            { // singularity at north pole
                v.X = (float)(2 * Math.Atan2(q.x, q.w)); // heading
                v.Y = (float)(Math.PI / 2f); // attitude
                v.Z = 0; // bank
                return v;
            }
            if (test < -0.499f)
            { // singularity at south pole
                v.X = (float)(-2f * Math.Atan2(q.x, q.w)); // headingq
                v.Y = -(float)(Math.PI / 2f); // attitude
                v.Z = 0; // bank
                return v;
            }
            double sqx = q.x * q.x;
            double sqy = q.y * q.y;
            double sqz = q.z * q.z;
            v.X = (float)Math.Atan2(2f * q.y * q.w - 2f * q.x * q.z, 1f - 2f * sqy - 2f * sqz); // heading
            v.Y = (float)Math.Asin(2f * test); // attitude
            v.Z = (float)Math.Atan2(2f * q.x * q.w - 2f * q.y * q.z, 1f - 2f * sqx - 2f * sqz); // bank

            return v;
        }

        public static Vector3 GetTrackerRotation(int tracker)
        {

            var rtn = new Vector3(0f);

            if (VRSys == null)
                return rtn;

            if (tracker > OpenVR.k_unMaxTrackedDeviceCount || tracker == -1)
                return rtn;

            var hmdTrkData = PosesLastFrame[tracker];

            if (hmdTrkData.bPoseIsValid && hmdTrkData.bDeviceIsConnected)
            {
                var hmdMtxData = hmdTrkData.mDeviceToAbsoluteTracking;
                var hmdRot = RotationMatrixToYPR(hmdMtxData);
                rtn = hmdRot;
            }
            return rtn;
        }

        public static uint GetHMD()
        {
            return 0;
        }


        private static uint GetControllerByRole(ETrackedControllerRole ctrlRole)
        {
            if (VRSys == null)
                return 0;

            for (uint i = 0; i < OpenVR.k_unMaxTrackedDeviceCount; i++)
            {
                var devClass = VRSys.GetTrackedDeviceClass(i);
                if (devClass != ETrackedDeviceClass.Controller)
                    continue;
                var role = VRSys.GetControllerRoleForTrackedDeviceIndex(i);
                if (role != ctrlRole)
                    continue;
                return i;
            }
            return 0xFFFFFFFF;
        }

        public static uint GetLeftHand()
        {
            return GetControllerByRole(ETrackedControllerRole.LeftHand);
        }

        public static uint GetRightHand()
        {
            return GetControllerByRole(ETrackedControllerRole.RightHand);
        }

    }
}
