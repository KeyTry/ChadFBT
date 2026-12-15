#include "startup_app.h"
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <vector>
#define CHECK(c) do { if (!(c)) { std::cerr << "FAILED " << __FILE__ << ":" << __LINE__ << " " #c << "\n"; std::exit(1); } } while (0)

// Stands in for IVRApplications: an application is installed while at least
// one registered manifest declares it, and the auto-launch flag is refused for
// an unknown application, as SteamVR does.
struct FakeApplications {
 std::set<std::string> manifests;
 // SteamVR-like key conflict: a second folder's manifest is refused while
 // another one already declares the key.
 bool one_manifest_per_key=false;
 bool autolaunch=false;
 vr::EVRApplicationError add_error=vr::VRApplicationError_None;
 vr::EVRApplicationError set_error=vr::VRApplicationError_None;
 std::vector<std::string> calls;
 vr::EVRApplicationError AddApplicationManifest(const char* path,bool temporary) {
  CHECK(!temporary);calls.push_back(std::string("add ")+path);
  if(add_error!=vr::VRApplicationError_None)return add_error;
  if(one_manifest_per_key && !manifests.empty() && !manifests.count(path))return vr::VRApplicationError_AppKeyAlreadyExists;
  manifests.insert(path);
  return vr::VRApplicationError_None;
 }
 uint32_t GetApplicationPropertyString(const char* key,vr::EVRApplicationProperty property,char* value,uint32_t length,vr::EVRApplicationError* error) {
  CHECK(std::strcmp(key,chadfbt::startup_app_key)==0);CHECK(property==vr::VRApplicationProperty_BinaryPath_String);
  if(manifests.empty()){*error=vr::VRApplicationError_UnknownApplication;return 0;}
  // The binary sits next to its manifest.
  std::string binary=*manifests.begin();
  binary.resize(binary.find_last_of('\\')+1);binary+="chadfbt.exe";
  CHECK(binary.size()+1<=length);
  std::memcpy(value,binary.c_str(),binary.size()+1);*error=vr::VRApplicationError_None;
  return static_cast<uint32_t>(binary.size()+1);
 }
 vr::EVRApplicationError RemoveApplicationManifest(const char* path) {
  calls.push_back(std::string("remove ")+path);
  manifests.erase(path);
  return vr::VRApplicationError_None;
 }
 bool IsApplicationInstalled(const char* key) {
  CHECK(std::strcmp(key,chadfbt::startup_app_key)==0);
  return !manifests.empty();
 }
 vr::EVRApplicationError SetApplicationAutoLaunch(const char* key,bool value) {
  CHECK(std::strcmp(key,chadfbt::startup_app_key)==0);
  calls.push_back(value?"autolaunch on":"autolaunch off");
  if(manifests.empty())return vr::VRApplicationError_UnknownApplication;
  if(set_error==vr::VRApplicationError_None)autolaunch=value;
  return set_error;
 }
 bool GetApplicationAutoLaunch(const char* key) {
  CHECK(std::strcmp(key,chadfbt::startup_app_key)==0);
  return autolaunch;
 }
};

int main(int argc,char** argv) {
 CHECK(argc==2);
 // The shipped manifest declares the key the helper registers, as an overlay
 // application (required for auto-launch), launching the app next to it.
 {
  std::ifstream file(argv[1]);CHECK(file.good());
  std::stringstream buffer;buffer<<file.rdbuf();
  const std::string text=buffer.str();
  CHECK(text.find(std::string("\"app_key\": \"")+chadfbt::startup_app_key+"\"")!=std::string::npos);
  CHECK(text.find("\"is_dashboard_overlay\": true")!=std::string::npos);
  CHECK(text.find("\"binary_path_windows\": \"chadfbt.exe\"")!=std::string::npos);
  const std::string path=argv[1];
  const std::string name=chadfbt::startup_manifest_name;
  CHECK(path.size()>=name.size() && path.compare(path.size()-name.size(),name.size(),name)==0);
 }
 const char* here="X:\\bundle\\chadfbt.vrmanifest";
 const char* elsewhere="X:\\other\\chadfbt.vrmanifest";
 {
  FakeApplications apps;
  auto state=chadfbt::startup_app_status(apps);
  CHECK(!state.installed && !state.autolaunch);
  state=chadfbt::register_startup_app(apps,here);
  CHECK(state.manifest_error==vr::VRApplicationError_None && state.autolaunch_error==vr::VRApplicationError_None);
  CHECK(state.installed && state.autolaunch);
  CHECK((apps.calls==std::vector<std::string>{std::string("add ")+here,"autolaunch on"}));
  // Registering again is harmless.
  state=chadfbt::register_startup_app(apps,here);
  CHECK(state.installed && state.autolaunch && apps.manifests.size()==1);
  apps.calls.clear();
  state=chadfbt::unregister_startup_app(apps,here);
  CHECK(!state.installed && !state.autolaunch);
  CHECK((apps.calls==std::vector<std::string>{"autolaunch off",std::string("remove ")+here}));
 }
 {
  // A rejected manifest never touches the auto-launch flag and reads back off.
  FakeApplications apps;apps.add_error=vr::VRApplicationError_InvalidManifest;
  const auto state=chadfbt::register_startup_app(apps,here);
  CHECK(state.manifest_error==vr::VRApplicationError_InvalidManifest);
  CHECK(!state.installed && !state.autolaunch && apps.calls.size()==1);
 }
 {
  // A refused flag is reported and the read-back state stays off.
  FakeApplications apps;apps.set_error=vr::VRApplicationError_InvalidApplication;
  const auto state=chadfbt::register_startup_app(apps,here);
  CHECK(state.autolaunch_error==vr::VRApplicationError_InvalidApplication);
  CHECK(state.installed && !state.autolaunch);
 }
 {
  // Still known through another folder's manifest: auto-launch is turned off
  // regardless, and the state says the application remains installed.
  FakeApplications apps;apps.manifests.insert(elsewhere);apps.autolaunch=true;
  const auto state=chadfbt::unregister_startup_app(apps,here);
  CHECK(state.installed && !state.autolaunch);
 }
 {
  // The folder moved: SteamVR refuses the key from the new folder until the
  // old folder's manifest is removed. Registering replaces it and says so.
  FakeApplications apps;apps.one_manifest_per_key=true;apps.manifests.insert(elsewhere);apps.autolaunch=true;
  const auto state=chadfbt::register_startup_app(apps,here);
  CHECK(state.manifest_error==vr::VRApplicationError_None && state.replaced_other_folder);
  CHECK(state.installed && state.autolaunch);
  CHECK((apps.manifests==std::set<std::string>{here}));
 }
 {
  // A key conflict that cannot be resolved stays an error, although the other
  // folder's registration still reads back installed with auto-launch on.
  struct Stuck : FakeApplications {
   vr::EVRApplicationError RemoveApplicationManifest(const char* path) { calls.push_back(std::string("remove ")+path);return vr::VRApplicationError_InvalidManifest; }
  } apps;
  apps.one_manifest_per_key=true;apps.manifests.insert(elsewhere);apps.autolaunch=true;
  const auto state=chadfbt::register_startup_app(apps,here);
  CHECK(state.manifest_error==vr::VRApplicationError_AppKeyAlreadyExists && !state.replaced_other_folder);
  CHECK(state.installed && state.autolaunch);
 }
 {
  // No manifest file left in this folder: the flag is still turned off and
  // nothing is removed.
  FakeApplications apps;apps.manifests.insert(elsewhere);apps.autolaunch=true;
  const auto state=chadfbt::unregister_startup_app(apps,nullptr);
  CHECK(state.installed && !state.autolaunch);
  CHECK((apps.calls==std::vector<std::string>{"autolaunch off"}));
 }
 {
  // Nothing registered: unregistering does not ask for a flag on an unknown application.
  FakeApplications apps;
  const auto state=chadfbt::unregister_startup_app(apps,here);
  CHECK(!state.installed && !state.autolaunch && state.autolaunch_error==vr::VRApplicationError_None);
  CHECK((apps.calls==std::vector<std::string>{std::string("remove ")+here}));
 }
 std::cout << "Startup application registration regressions passed.\n";
 return 0;
}
