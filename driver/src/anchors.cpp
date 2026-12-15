#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <tlhelp32.h>
#include "openvr.h"
#include "wire.h"
#include "tracker_roles.h"
#include "startup_app.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <timeapi.h>
#pragma comment(lib,"winmm.lib")
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
// std::this_thread::sleep_for(10ms) rounds up to the ~15.6 ms system tick
// (measured 64 Hz). Pace with a high-resolution waitable timer (Windows 10
// 1803+), falling back to a 1 ms timer period with Sleep.
class Pacer {
 HANDLE timer=nullptr; bool raised_period=false;
public:
 Pacer() {
  timer=CreateWaitableTimerExW(nullptr,nullptr,CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,TIMER_ALL_ACCESS);
  if(!timer) raised_period=timeBeginPeriod(1)==TIMERR_NOERROR;
 }
 ~Pacer() { if(timer)CloseHandle(timer); if(raised_period)timeEndPeriod(1); }
 Pacer(const Pacer&)=delete; Pacer& operator=(const Pacer&)=delete;
 bool high_resolution() const {return timer!=nullptr;}
 void wait_until(std::chrono::steady_clock::time_point deadline) {
  const auto remaining=deadline-std::chrono::steady_clock::now();
  if(remaining<=std::chrono::steady_clock::duration::zero()) return;
  if(timer) {
   LARGE_INTEGER due{}; due.QuadPart=-(std::max<LONGLONG>)(1,std::chrono::duration_cast<std::chrono::nanoseconds>(remaining).count()/100);
   if(SetWaitableTimer(timer,&due,0,nullptr,nullptr,FALSE) && WaitForSingleObject(timer,INFINITE)==WAIT_OBJECT_0) return;
  }
  Sleep(static_cast<DWORD>((std::max<long long>)(1,std::chrono::duration_cast<std::chrono::milliseconds>(remaining).count())));
 }
};
static constexpr auto anchor_period=std::chrono::microseconds(5000); // ~200 Hz
// SteamVR velocities that are nonfinite or out of protocol range are sent as
// zero; the pose itself stays valid (the receiver would otherwise drop the frame).
static void copy_velocity(const vr::HmdVector3_t& in,float max,float* out) {
 float v[3]={in.v[0],in.v[1],in.v[2]};
 if(bounded_vector(v,max)) std::memcpy(out,v,sizeof(v)); else std::memset(out,0,sizeof(v));
}
// Background mode must never start SteamVR. Check first to give the user a clear
// status; VRApplication_Background independently asks OpenVR not to start it.
static bool steamvr_running() {
 HANDLE snapshot=CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS,0);
 if(snapshot==INVALID_HANDLE_VALUE)return false;
 PROCESSENTRY32W entry{};entry.dwSize=sizeof(entry);bool found=false;
 if(Process32FirstW(snapshot,&entry)) do {if(_wcsicmp(entry.szExeFile,L"vrserver.exe")==0){found=true;break;}} while(Process32NextW(snapshot,&entry));
 CloseHandle(snapshot);return found;
}
static std::atomic<bool> running{true};
BOOL WINAPI signal_handler(DWORD) {running=false;return TRUE;}
// Reject generic trackers and ChadFBT's own devices so an elbow tracker can
// never close a feedback loop by being read back as a hand controller anchor.
static bool is_chadfbt_device(vr::IVRSystem* sys,uint32_t index) {
 char system_name[128]{};
 vr::ETrackedPropertyError err=vr::TrackedProp_Success;
 sys->GetStringTrackedDeviceProperty(index,vr::Prop_TrackingSystemName_String,system_name,sizeof(system_name),&err);
 return err==vr::TrackedProp_Success && std::strcmp(system_name,"chadfbt")==0;
}
static uint32_t find_hand_anchor(vr::IVRSystem* sys,vr::ETrackedControllerRole role) {
 const uint32_t index=sys->GetTrackedDeviceIndexForControllerRole(role);
 if(index>=vr::k_unMaxTrackedDeviceCount) return vr::k_unTrackedDeviceIndexInvalid;
 if(sys->GetTrackedDeviceClass(index)!=vr::TrackedDeviceClass_Controller) return vr::k_unTrackedDeviceIndexInvalid;
 if(is_chadfbt_device(sys,index)) return vr::k_unTrackedDeviceIndexInvalid;
 return index;
}
static void flatten_matrix(const vr::HmdMatrix34_t& src,float out[12]) {
 for(int i=0;i<3;++i) for(int j=0;j<4;++j) out[i*4+j]=src.m[i][j];
}
static void set_identity_3x4(float out[12]) {
 static constexpr float identity[12]={1,0,0,0, 0,1,0,0, 0,0,1,0};
 std::memcpy(out,identity,sizeof(identity));
}
// Use only known, constant serials in the JSON, so no runtime strings require escaping.
// Serial suffixes identify driver slots; SteamVR user-assigned roles are separate.
static int inspect(vr::IVRSystem* sys) {
 const char* slots[]={"hip","chest","left_foot","right_foot","left_knee","right_knee","left_elbow","right_elbow"};
 vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount]{};
 sys->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseStanding,0,poses,vr::k_unMaxTrackedDeviceCount);
 const auto& hmd=poses[vr::k_unTrackedDeviceIndex_Hmd];
 float hmd_matrix[12]; flatten_matrix(hmd.mDeviceToAbsoluteTracking,hmd_matrix);
 const bool hmd_valid=hmd.bDeviceIsConnected && hmd.bPoseIsValid && hmd.eTrackingResult==vr::TrackingResult_Running_OK && rigid(hmd_matrix);
 std::printf("{\"space\":\"standing\",\"hmd\":{\"connected\":%s,\"pose_valid\":%s,\"tracking_result\":%d,\"height_m\":",
     hmd.bDeviceIsConnected?"true":"false",hmd_valid?"true":"false",static_cast<int>(hmd.eTrackingResult));
 if(hmd_valid)std::printf("%.9g",static_cast<double>(hmd_matrix[7]));else std::printf("null");
 std::printf("}");
 auto print_hand=[&](const char* name,vr::ETrackedControllerRole role) {
  const uint32_t index=find_hand_anchor(sys,role);
  std::printf(",\"%s\":{\"present\":%s",name,index<vr::k_unMaxTrackedDeviceCount?"true":"false");
  if(index<vr::k_unMaxTrackedDeviceCount){
   const auto& pose=poses[index]; float mat[12]; flatten_matrix(pose.mDeviceToAbsoluteTracking,mat);
   const bool valid=pose.bDeviceIsConnected && pose.bPoseIsValid && pose.eTrackingResult==vr::TrackingResult_Running_OK && rigid(mat);
   std::printf(",\"index\":%u,\"connected\":%s,\"pose_valid\":%s,\"tracking_result\":%d,\"position_m\":",
       index,pose.bDeviceIsConnected?"true":"false",valid?"true":"false",static_cast<int>(pose.eTrackingResult));
   if(valid)std::printf("[%.9g,%.9g,%.9g]",static_cast<double>(mat[3]),static_cast<double>(mat[7]),static_cast<double>(mat[11]));
   else std::printf("null");
  }
  std::printf("}");
 };
 print_hand("left_hand",vr::TrackedControllerRole_LeftHand);
 print_hand("right_hand",vr::TrackedControllerRole_RightHand);
 std::printf(",\"trackers\":[");
 for(int slot=0;slot<8;++slot){
  char expected[64];std::snprintf(expected,sizeof(expected),"chadfbt_%s",slots[slot]);
  uint32_t index=vr::k_unTrackedDeviceIndexInvalid;
  for(uint32_t i=0;i<vr::k_unMaxTrackedDeviceCount;++i){
   char serial[128]{};vr::ETrackedPropertyError err=vr::TrackedProp_Success;
   sys->GetStringTrackedDeviceProperty(i,vr::Prop_SerialNumber_String,serial,sizeof(serial),&err);
   if(err==vr::TrackedProp_Success && std::strcmp(serial,expected)==0){index=i;break;}
  }
  if(slot)std::printf(",");
  std::printf("{\"slot\":\"%s\",\"serial\":\"%s\",\"present\":%s",slots[slot],expected,index<vr::k_unMaxTrackedDeviceCount?"true":"false");
  if(index<vr::k_unMaxTrackedDeviceCount){
   const auto& pose=poses[index];float mat[12];flatten_matrix(pose.mDeviceToAbsoluteTracking,mat);
   const bool valid=pose.bDeviceIsConnected && pose.bPoseIsValid && pose.eTrackingResult==vr::TrackingResult_Running_OK && rigid(mat);
   std::printf(",\"index\":%u,\"connected\":%s,\"pose_valid\":%s,\"tracking_result\":%d,\"position_m\":",index,pose.bDeviceIsConnected?"true":"false",valid?"true":"false",static_cast<int>(pose.eTrackingResult));
   if(valid)std::printf("[%.9g,%.9g,%.9g]",static_cast<double>(mat[3]),static_cast<double>(mat[7]),static_cast<double>(mat[11]));else std::printf("null");
  }
  std::printf("}");
 }
 std::printf("]}\n");return 0;
}
template<std::size_t N>
static int assign_roles(vr::IVRSettings& settings,const std::array<chadfbt::TrackerRoleAssignment,N>& roles,const char* label) {
 const auto results=chadfbt::assign_tracker_roles(settings,roles);
 std::size_t verified=0;
 for(std::size_t i=0;i<results.size();++i){
  const auto& request=roles[i];const auto& result=results[i];
  if(result.verified(request)){
   ++verified;std::printf("Verified %s = %s\n",request.key,request.role);
  }else{
   std::fprintf(stderr,"FAILED %s -> %s: write=%s (%d), read=%s (%d), read-back='%s'\n",
       request.key,request.role,settings.GetSettingsErrorNameFromEnum(result.write_error),static_cast<int>(result.write_error),
       settings.GetSettingsErrorNameFromEnum(result.read_error),static_cast<int>(result.read_error),result.read_value);
  }
 }
 std::printf("Verified %zu of %zu requested ChadFBT %s tracker roles.\n",verified,results.size(),label);
 if(verified!=results.size())std::fprintf(stderr,"Role writes are independent; successful writes remain applied. Review the failures before retrying.\n");
 return verified==results.size()?0:1;
}
// Full UTF-8 path of chadfbt.vrmanifest next to this helper, or empty when the
// file is absent (a development build: only the packaged bundle ships it).
static std::string startup_manifest_path() {
 wchar_t module[32768];
 const DWORD length=GetModuleFileNameW(nullptr,module,static_cast<DWORD>(std::size(module)));
 if(length==0||length>=std::size(module))return {};
 std::wstring path(module,length);
 const auto slash=path.find_last_of(L"\\/");
 if(slash==std::wstring::npos)return {};
 path.resize(slash+1);
 for(const char* c=chadfbt::startup_manifest_name;*c;++c)path.push_back(static_cast<wchar_t>(*c));
 const DWORD attributes=GetFileAttributesW(path.c_str());
 if(attributes==INVALID_FILE_ATTRIBUTES||(attributes&FILE_ATTRIBUTE_DIRECTORY))return {};
 const int bytes=WideCharToMultiByte(CP_UTF8,WC_ERR_INVALID_CHARS,path.c_str(),static_cast<int>(path.size()),nullptr,0,nullptr,nullptr);
 if(bytes<=0)return {};
 std::string utf8(static_cast<std::size_t>(bytes),'\0');
 WideCharToMultiByte(CP_UTF8,WC_ERR_INVALID_CHARS,path.c_str(),static_cast<int>(path.size()),utf8.data(),bytes,nullptr,nullptr);
 return utf8;
}
enum class StartupAction {Status,Register,Unregister};
// Every outcome is the state SteamVR reads back, not what the writes returned.
static int startup_app(vr::IVRApplications& apps,StartupAction action) {
 if(action==StartupAction::Status){
  const auto state=chadfbt::startup_app_status(apps);
  std::printf("ChadFBT is %s with SteamVR; start with SteamVR is %s.\n",state.installed?"registered":"not registered",state.autolaunch?"on":"off");
  return 0;
 }
 const std::string manifest=startup_manifest_path();
 if(manifest.empty() && action==StartupAction::Unregister){
  // No manifest here to remove, but the flag can still be turned off.
  const auto state=chadfbt::unregister_startup_app(apps,nullptr);
  if(state.autolaunch||state.autolaunch_error!=vr::VRApplicationError_None){
   std::fprintf(stderr,"SteamVR did not turn start with SteamVR off for ChadFBT: auto-launch=%s (%d)\n",
       apps.GetApplicationsErrorNameFromEnum(state.autolaunch_error),static_cast<int>(state.autolaunch_error));
   return 1;
  }
  std::printf(state.installed
      ?"Start with SteamVR is off. No manifest was found next to the helper, so the existing registration was left in place.\n"
      :"ChadFBT is not registered with SteamVR.\n");
  return 0;
 }
 if(manifest.empty()){
  std::fprintf(stderr,"%s was not found next to the helper; use the packaged ChadFBT folder (tools\\package.ps1).\n",chadfbt::startup_manifest_name);
  return 1;
 }
 if(action==StartupAction::Register){
  const auto state=chadfbt::register_startup_app(apps,manifest.c_str());
  if(state.manifest_error==vr::VRApplicationError_None && state.autolaunch_error==vr::VRApplicationError_None && state.installed && state.autolaunch){
   std::printf(state.replaced_other_folder
       ?"SteamVR accepted the startup registration for this folder, replacing one from another folder.\n"
       :"SteamVR accepted the startup registration for this folder.\n");
   return 0;
  }
  std::fprintf(stderr,"SteamVR did not accept the startup registration: manifest=%s (%d), auto-launch=%s (%d), registered=%s, start with SteamVR=%s\n",
      apps.GetApplicationsErrorNameFromEnum(state.manifest_error),static_cast<int>(state.manifest_error),
      apps.GetApplicationsErrorNameFromEnum(state.autolaunch_error),static_cast<int>(state.autolaunch_error),
      state.installed?"yes":"no",state.autolaunch?"on":"off");
  return 1;
 }
 const auto state=chadfbt::unregister_startup_app(apps,manifest.c_str());
 if(state.autolaunch||state.autolaunch_error!=vr::VRApplicationError_None){
  std::fprintf(stderr,"SteamVR did not turn start with SteamVR off for ChadFBT: manifest=%s (%d), auto-launch=%s (%d)\n",
      apps.GetApplicationsErrorNameFromEnum(state.manifest_error),static_cast<int>(state.manifest_error),
      apps.GetApplicationsErrorNameFromEnum(state.autolaunch_error),static_cast<int>(state.autolaunch_error));
  return 1;
 }
 std::printf(state.installed
     ?"Start with SteamVR is off. ChadFBT is still registered with SteamVR from another folder.\n"
     :"Start with SteamVR is off and this folder's registration was removed.\n");
 return 0;
}
int main(int argc,char** argv){
 const bool inspect_only=argc==2 && std::strcmp(argv[1],"--inspect")==0;
 const bool assign_core=argc==2 && std::strcmp(argv[1],"--assign-core-roles")==0;
 const bool assign_all=argc==2 && std::strcmp(argv[1],"--assign-all-roles")==0;
 const bool startup_status=argc==2 && std::strcmp(argv[1],"--startup-status")==0;
 const bool startup_register=argc==2 && std::strcmp(argv[1],"--register-startup")==0;
 const bool startup_unregister=argc==2 && std::strcmp(argv[1],"--unregister-startup")==0;
 const bool startup_any=startup_status||startup_register||startup_unregister;
 if(argc>1 && !inspect_only && !assign_core && !assign_all && !startup_any){
  std::fprintf(stderr,"Usage: chadfbt-anchors.exe [--inspect | --assign-core-roles | --assign-all-roles | --startup-status | --register-startup | --unregister-startup]\n");
  return 2;
 }
 SetConsoleCtrlHandler(signal_handler,TRUE);
 if(!steamvr_running()){std::fprintf(stderr,"SteamVR is not running; start SteamVR before the anchor helper.\n");return 1;}
 // Search the helper's own directory first, never the working directory or PATH.
 // System32 must stay on the search path: with the application directory alone
 // openvr_api.dll cannot resolve the user profile folder and VR_Init fails with
 // VRInitError_Init_PathRegistryNotFound (110) although SteamVR is running.
 HMODULE dll=LoadLibraryExW(L"openvr_api.dll",nullptr,LOAD_LIBRARY_SEARCH_APPLICATION_DIR|LOAD_LIBRARY_SEARCH_SYSTEM32);
 if(!dll) dll=LoadLibraryW(L"openvr_api.dll");
 if(!dll){std::fprintf(stderr,"openvr_api.dll not found next to helper\n");return 1;}
 using InitFn=uint32_t(__cdecl*)(vr::EVRInitError*,vr::EVRApplicationType,const char*); using GetFn=void*(__cdecl*)(const char*,vr::EVRInitError*); using ShutdownFn=void(__cdecl*)();
 auto init=(InitFn)GetProcAddress(dll,"VR_InitInternal2");auto get=(GetFn)GetProcAddress(dll,"VR_GetGenericInterface");auto shutdown=(ShutdownFn)GetProcAddress(dll,"VR_ShutdownInternal");
 if(!init||!get||!shutdown){std::fprintf(stderr,"Invalid OpenVR runtime library\n");FreeLibrary(dll);return 1;}
 vr::EVRInitError error=vr::VRInitError_None;init(&error,vr::VRApplication_Background,nullptr);
 if(error!=vr::VRInitError_None){
  // Installation errors do not clear up by retrying; word them differently from
  // the transient ones (SteamVR starting or shutting down) so the app reports them.
  const bool installation=error==vr::VRInitError_Init_InstallationNotFound||error==vr::VRInitError_Init_InstallationCorrupt||error==vr::VRInitError_Init_VRClientDLLNotFound||error==vr::VRInitError_Init_PathRegistryNotFound;
  std::fprintf(stderr,installation?"OpenVR runtime could not be loaded: %d\n":"OpenVR initialization failed: %d\n",error);FreeLibrary(dll);return 1;}
 auto sys=(vr::IVRSystem*)get(vr::IVRSystem_Version,&error);
 if(!sys||error!=vr::VRInitError_None){std::fprintf(stderr,"OpenVR system unavailable: %d\n",error);shutdown();FreeLibrary(dll);return 1;}
 if(inspect_only){int result=inspect(sys);shutdown();FreeLibrary(dll);return result;}
 if(assign_core || assign_all){
  auto settings=(vr::IVRSettings*)get(vr::IVRSettings_Version,&error);
  if(!settings||error!=vr::VRInitError_None){std::fprintf(stderr,"OpenVR settings unavailable: %d\n",error);shutdown();FreeLibrary(dll);return 1;}
  int result=assign_all ? assign_roles(*settings,chadfbt::all_tracker_roles,"all") : assign_roles(*settings,chadfbt::core_tracker_roles,"core");
  shutdown();FreeLibrary(dll);return result;
 }
 if(startup_any){
  auto apps=(vr::IVRApplications*)get(vr::IVRApplications_Version,&error);
  if(!apps||error!=vr::VRInitError_None){std::fprintf(stderr,"OpenVR applications interface unavailable: %d\n",error);shutdown();FreeLibrary(dll);return 1;}
  int result=startup_app(*apps,startup_register?StartupAction::Register:startup_unregister?StartupAction::Unregister:StartupAction::Status);
  shutdown();FreeLibrary(dll);return result;
 }
 WSADATA w{};if(WSAStartup(MAKEWORD(2,2),&w)){shutdown();FreeLibrary(dll);return 1;}
 SOCKET s=socket(AF_INET,SOCK_DGRAM,IPPROTO_UDP);if(s==INVALID_SOCKET){WSACleanup();shutdown();FreeLibrary(dll);return 1;}
 sockaddr_in dest{};dest.sin_family=AF_INET;dest.sin_addr.s_addr=htonl(INADDR_LOOPBACK);dest.sin_port=htons(39571); uint64_t session=(GetTickCount64()<<16)^GetCurrentProcessId();if(!session)session=1;uint64_t sequence=0;
 Pacer pacer; if(!pacer.high_resolution())std::fprintf(stderr,"High-resolution timer unavailable; using 1 ms timer period.\n");
 auto next_send=std::chrono::steady_clock::now();
 while(running){
  vr::VREvent_t event{};
  while(sys->PollNextEvent(&event,sizeof(event))){if(event.eventType==vr::VREvent_Quit){sys->AcknowledgeQuit_Exiting();running=false;break;}}
  if(!running)break;
  // Re-read raw->standing after poses to avoid torn frames across a recenter.
  float original[12]{};
  vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount]{};
  bool consistent=false;
  bool transform_rigid=false;
  for(int attempt=0;attempt<2;++attempt){
   flatten_matrix(sys->GetRawZeroPoseToStandingAbsoluteTrackingPose(),original);
   sys->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseStanding,0,poses,vr::k_unMaxTrackedDeviceCount);
   float after[12]{};
   flatten_matrix(sys->GetRawZeroPoseToStandingAbsoluteTrackingPose(),after);
   if(!rigid(original) || !rigid(after)){
    transform_rigid=false;
    consistent=true;
    break;
   }
   bool match=true;
   for(int i=0;i<12;++i) if(std::fabs(original[i]-after[i])>1e-5f){match=false;break;}
   if(match){
    transform_rigid=true;
    consistent=true;
    break;
   }
  }
  if(consistent){
   AnchorFrame frame{};memcpy(frame.header.magic,"CFBA",4);frame.header.version=kWireVersion;frame.header.flags=0;frame.header.session=session;frame.header.sequence=++sequence;
   for(int i=0;i<3;++i) frame.poses[i].q[0]=1;
   float* m=frame.header.raw_from_standing;
   if(transform_rigid){
    invert_rigid(original,m);
    if(!rigid(m)) transform_rigid=false;
   }
   if(!transform_rigid){
    // Emit a valid identity-transform heartbeat with all poses invalid so the bridge does not drop frames.
    set_identity_3x4(m);
   } else {
    uint32_t indices[]={vr::k_unTrackedDeviceIndex_Hmd,find_hand_anchor(sys,vr::TrackedControllerRole_LeftHand),find_hand_anchor(sys,vr::TrackedControllerRole_RightHand)};
    for(int i=0;i<3;++i){
     auto& out=frame.poses[i];
     const auto index=indices[i];
     if(index>=vr::k_unMaxTrackedDeviceCount||!poses[index].bPoseIsValid||!poses[index].bDeviceIsConnected||poses[index].eTrackingResult!=vr::TrackingResult_Running_OK)continue;
     float flat[12]; flatten_matrix(poses[index].mDeviceToAbsoluteTracking,flat);
     if(!rigid(flat))continue;
     for(int row=0;row<3;++row)out.p[row]=flat[row*4+3];
     double q[4]; quat_from_matrix(flat,q);
     const double qnorm=std::sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
     if(!std::isfinite(qnorm)||qnorm<1e-12){out=WirePose{};out.q[0]=1;continue;}
     for(int j=0;j<4;++j)out.q[j]=static_cast<float>(q[j]/qnorm);
     // Standing-space velocities from the same TrackedDevicePose_t (vAngularVelocity frame: see PROTOCOL.md).
     copy_velocity(poses[index].vVelocity,kMaxLinearSpeed,out.v);copy_velocity(poses[index].vAngularVelocity,kMaxAngularSpeed,out.w);
     out.valid=valid_pose(out)?1:0; if(!out.valid){out=WirePose{};out.q[0]=1;}
    }
   }
   sendto(s,(const char*)&frame,sizeof(frame),0,(sockaddr*)&dest,sizeof(dest));
  }
  // Fixed-rate schedule; after a stall, resynchronise instead of bursting.
  next_send+=anchor_period; const auto now=std::chrono::steady_clock::now();
  if(next_send<now-anchor_period)next_send=now; pacer.wait_until(next_send);
 }
 closesocket(s);WSACleanup();shutdown();FreeLibrary(dll);return 0;
}



