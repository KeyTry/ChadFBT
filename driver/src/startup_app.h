#pragma once
#include "openvr.h"
#include <string>

// Registration of the ChadFBT application with SteamVR so SteamVR can start it
// ("Choose startup overlay apps"). SteamVR only accepts the auto-launch flag
// for applications whose manifest declares is_dashboard_overlay; ChadFBT draws
// no overlay. The functions are templates over the IVRApplications interface
// so the sequencing can be tested without a running SteamVR.
namespace chadfbt {
// Must match "app_key" in chadfbt.vrmanifest (checked by startup_app_tests).
inline constexpr char startup_app_key[]="chadfbt.app";
inline constexpr char startup_manifest_name[]="chadfbt.vrmanifest";

struct StartupAppState {
 vr::EVRApplicationError manifest_error=vr::VRApplicationError_None;
 vr::EVRApplicationError autolaunch_error=vr::VRApplicationError_None;
 // Read back from SteamVR after the request, never assumed from the writes.
 bool installed=false;
 bool autolaunch=false;
 // Register only: a manifest registered from another folder was replaced.
 bool replaced_other_folder=false;
};

// The manifest that would sit next to the binary SteamVR currently launches
// for the key, or empty when SteamVR does not know the application.
template<class Applications>
inline std::string registered_manifest_path(Applications& apps) {
 char binary[4096]{};
 vr::EVRApplicationError error=vr::VRApplicationError_None;
 apps.GetApplicationPropertyString(startup_app_key,vr::VRApplicationProperty_BinaryPath_String,binary,sizeof(binary),&error);
 binary[sizeof(binary)-1]='\0';
 if(error!=vr::VRApplicationError_None)return {};
 std::string path(binary);
 const auto slash=path.find_last_of("\\/");
 if(slash==std::string::npos)return {};
 path.resize(slash+1);
 return path+startup_manifest_name;
}

template<class Applications>
inline StartupAppState startup_app_status(Applications& apps) {
 StartupAppState state;
 state.installed=apps.IsApplicationInstalled(startup_app_key);
 state.autolaunch=state.installed && apps.GetApplicationAutoLaunch(startup_app_key);
 return state;
}

// Adds the manifest and turns auto-launch on. Succeeded only when both calls
// returned no error and the returned state reads back installed and
// autolaunch: the read-back alone could be another folder's registration.
// When SteamVR refuses the manifest because the key is already registered from
// another folder (the ChadFBT folder was moved or copied), that folder's
// manifest is removed and the add is retried once.
template<class Applications>
inline StartupAppState register_startup_app(Applications& apps,const char* manifest_full_path) {
 StartupAppState state;
 state.manifest_error=apps.AddApplicationManifest(manifest_full_path,false);
 if(state.manifest_error==vr::VRApplicationError_AppKeyAlreadyExists){
  const std::string other=registered_manifest_path(apps);
  if(!other.empty() && other!=manifest_full_path){
   apps.RemoveApplicationManifest(other.c_str());
   state.manifest_error=apps.AddApplicationManifest(manifest_full_path,false);
   state.replaced_other_folder=state.manifest_error==vr::VRApplicationError_None;
  }
 }
 if(state.manifest_error==vr::VRApplicationError_None && apps.IsApplicationInstalled(startup_app_key))
  state.autolaunch_error=apps.SetApplicationAutoLaunch(startup_app_key,true);
 const StartupAppState read=startup_app_status(apps);
 state.installed=read.installed;state.autolaunch=read.autolaunch;
 return state;
}

// Turns auto-launch off first, so it stays off even when the application
// remains known to SteamVR through a manifest registered from another folder,
// then removes this folder's manifest (skipped for a null path: the manifest
// file is gone, but the flag can still be turned off). Succeeded when the flag
// write returned no error and autolaunch reads back false; `installed` still
// true means a manifest remains registered.
template<class Applications>
inline StartupAppState unregister_startup_app(Applications& apps,const char* manifest_full_path) {
 StartupAppState state;
 if(apps.IsApplicationInstalled(startup_app_key))
  state.autolaunch_error=apps.SetApplicationAutoLaunch(startup_app_key,false);
 if(manifest_full_path)state.manifest_error=apps.RemoveApplicationManifest(manifest_full_path);
 const StartupAppState read=startup_app_status(apps);
 state.installed=read.installed;state.autolaunch=read.autolaunch;
 return state;
}
} // namespace chadfbt
