#include "qdog_lidar_bridge/fixed_self_filter.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using qdog_lidar_bridge::FixedSelfBox;

static void require(bool condition,const char* message){if(!condition)throw std::runtime_error(message);}

int main(){
  try {
    FixedSelfBox torso;
    torso.center={{.0000000149,0.,-.0000000931}};
    torso.half_size={{.5114000399/2.,.2623988647/2.,.1864956204/2.}};
    require(torso.contains(0.,0.,0.),"torso interior was retained");
    require(torso.contains(.25570001995,0.,0.),"torso boundary was retained");
    require(!torso.contains(.27,0.,0.),"near front obstacle removed");
    require(!torso.contains(0.,.15,0.),"near side obstacle removed");
    require(!torso.contains(0.,0.,.11),"obstacle above torso removed");
    for(double ground:{-.55,-.10})
      for(double x:{-.4,0.,.4})for(double y:{-.2,0.,.2})
        require(!torso.contains(x,y,ground),"standing/prone floor removed");
    require(!torso.contains(std::numeric_limits<double>::quiet_NaN(),0.,0.),"invalid point inside box");

    FixedSelfBox housing;
    housing.center={{.4,.0,.18}};housing.half_size={{.0325,.0325,.03}};
    const double roll=.695147994,yaw=1.5707963267948966;
    const double c=std::cos(roll),s=std::sin(roll),cy=std::cos(yaw),sy=std::sin(yaw);
    housing.rotation={{cy,-sy*c,sy*s,sy,cy*c,-cy*s,0.,s,c}};
    auto body=[&](double x,double y,double z){
      return std::array<double,3>{{housing.center[0]+housing.rotation[0]*x+housing.rotation[1]*y+housing.rotation[2]*z,
        housing.center[1]+housing.rotation[3]*x+housing.rotation[4]*y+housing.rotation[5]*z,
        housing.center[2]+housing.rotation[6]*x+housing.rotation[7]*y+housing.rotation[8]*z}};
    };
    auto inside=body(.02,-.02,.02),boundary=body(0.,0.,.03),outside=body(0.,0.,.04);
    require(housing.contains(inside[0],inside[1],inside[2]),"rotated housing interior retained");
    require(housing.contains(boundary[0],boundary[1],boundary[2]),"rotated housing boundary retained");
    require(!housing.contains(outside[0],outside[1],outside[2]),"point beyond housing removed");
    require(!housing.contains(.4,0.,-.1),"floor below housing removed");
    std::cout<<"PASS: fixed body/housing, rotation, boundaries, floor and near obstacles\n";
    return 0;
  }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
