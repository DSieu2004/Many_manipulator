#include <tinyxml2.h>
#include <iostream>
#include <stdexcept>
#include <string>

int main(int argc, char **argv) {
  try {
    if (argc != 3 && argc != 4) throw std::runtime_error("Usage: compose_model INPUT OUTPUT [spindle]");
    tinyxml2::XMLDocument doc;
    if (doc.LoadFile(argv[1]) != tinyxml2::XML_SUCCESS)
      throw std::runtime_error(doc.ErrorStr());
    auto *root = doc.RootElement();
    root->SetAttribute("model", "ur10e_with_robotiq_2f85");
    root->FirstChildElement("compiler")->SetAttribute("meshdir", "vendor/universal_robots_ur10e/assets");
    root->FirstChildElement("option")->SetAttribute("cone", "elliptic");
    root->FirstChildElement("option")->SetAttribute("impratio", "10");
    auto *gripper = doc.NewElement("model");
    gripper->SetAttribute("name", "robotiq");
    gripper->SetAttribute("file", "vendor/robotiq_2f85/2f85.xml");
    root->FirstChildElement("asset")->InsertEndChild(gripper);
    auto *body = root->FirstChildElement("worldbody")->FirstChildElement("body");
    while (body && std::string(body->Attribute("name")) != "wrist_3_link")
      body = body->FirstChildElement("body");
    if (!body) throw std::runtime_error("Upstream wrist_3_link was not found");
    auto *frame = doc.NewElement("frame");
    frame->SetAttribute("pos", "0 0.1 0");
    frame->SetAttribute("quat", "-1 1 0 0");
    auto *attach = doc.NewElement("attach");
    attach->SetAttribute("model", "robotiq");
    attach->SetAttribute("body", "base_mount");
    attach->SetAttribute("prefix", "gripper_");
    if (argc == 4) {
      auto *rotor = doc.NewElement("body");
      rotor->SetAttribute("name", "gripper_spindle");
      auto *joint = doc.NewElement("joint");
      joint->SetAttribute("name", "spindle_joint");
      joint->SetAttribute("axis", "0 0 1");
      joint->SetAttribute("limited", "false");
      joint->SetAttribute("damping", "0.01");
      joint->SetAttribute("armature", "0.003");
      rotor->InsertEndChild(joint);
      auto *ring = doc.NewElement("geom");
      ring->SetAttribute("type", "cylinder");
      ring->SetAttribute("size", "0.045 0.012");
      ring->SetAttribute("rgba", "0.9 0.65 0.12 1");
      ring->SetAttribute("mass", "0.12");
      ring->SetAttribute("contype", "0"); ring->SetAttribute("conaffinity", "0");
      rotor->InsertEndChild(ring);
      rotor->InsertEndChild(attach); frame->InsertEndChild(rotor);
      auto *motor = doc.NewElement("position");
      motor->SetAttribute("name", "spindle_motor"); motor->SetAttribute("joint", "spindle_joint");
      motor->SetAttribute("kp", "2"); motor->SetAttribute("kv", "0.15");
      motor->SetAttribute("ctrllimited", "false");
      motor->SetAttribute("forcelimited", "true"); motor->SetAttribute("forcerange", "-0.4 0.4");
      root->FirstChildElement("actuator")->InsertEndChild(motor);
      auto *contact = root->FirstChildElement("contact");
      if (!contact) { contact=doc.NewElement("contact");root->InsertEndChild(contact); }
      // Inserting the rotary joint prevents static-body fusion. Preserve the
      // connected wrist/tool-housing exclusions of the original assembly.
      for (const char *housing : {"gripper_base_mount", "gripper_base"}) {
        auto *exclude=doc.NewElement("exclude");
        exclude->SetAttribute("body1", "wrist_2_link"); exclude->SetAttribute("body2", housing);
        contact->InsertEndChild(exclude);
      }
    } else frame->InsertEndChild(attach);
    body->InsertEndChild(frame);
    // Scene initialization uses named joints; the upstream six-joint key is no longer valid.
    if (auto *keys = root->FirstChildElement("keyframe")) root->DeleteChild(keys);
    auto *world = root->FirstChildElement("worldbody");
    if (auto *light = world->FirstChildElement("light")) world->DeleteChild(light);
    if (doc.SaveFile(argv[2]) != tinyxml2::XML_SUCCESS) throw std::runtime_error(doc.ErrorStr());
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
