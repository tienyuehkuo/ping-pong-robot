#include <cmath>
#include <fstream>
#include <iostream>
#include "ball_contact.hh"

int main(int argc, char **argv)
{
  try
  {
    if (argc != 2) throw std::runtime_error("fixture path required");
    std::ifstream input(argv[1]);
    const auto fixture = nlohmann::json::parse(input);
    ping_pong_sim::BallContact model;
    for (const auto &c : fixture.at("cases"))
    {
      const auto &v=c.at("velocity"), &w=c.at("spin");
      const auto actual = model.Table(
          {v.at(0).get<double>(),v.at(1).get<double>(),v.at(2).get<double>()},
          {w.at(0).get<double>(),w.at(1).get<double>(),w.at(2).get<double>()});
      if (std::abs(actual.restitution-c.at("restitution").get<double>()) > 1e-12 ||
          std::abs(actual.friction-c.at("friction").get<double>()) > 1e-12 ||
          actual.empirical != c.at("empirical").get<bool>())
        throw std::runtime_error("native contact parity failed: "+c.at("name").get<std::string>());
    }
    std::cout << "all native table-contact fixture cases passed\n";
    return 0;
  }
  catch (const std::exception &e) { std::cerr << e.what() << "\n"; return 1; }
}
