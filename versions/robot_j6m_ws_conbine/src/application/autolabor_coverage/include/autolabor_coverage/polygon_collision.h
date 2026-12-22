#pragma once
#include <costmap_2d/costmap_2d.h>
#include <geometry_msgs/Point.h>
#include <algorithm>
#include <cmath>
#include <vector>

namespace autolabor_coverage {
// Whole convex polygon versus occupied/unknown cell interiors. The summed
// area table skips empty boxes; it never substitutes a point or circle model.
class PolygonCollision {
 public:
  PolygonCollision(const costmap_2d::Costmap2D& map,
                   const std::vector<geometry_msgs::Point>& footprint)
      : map_(map),footprint_(footprint),world_(footprint.size()),
        stride_(map.getSizeInCellsX()+1),
        integral_(stride_*(map.getSizeInCellsY()+1),0) {
    for(unsigned y=0;y<map_.getSizeInCellsY();++y) {
      unsigned row=0;
      for(unsigned x=0;x<map_.getSizeInCellsX();++x) {
        row+=map_.getCost(x,y)>=254;
        integral_[(y+1)*stride_+x+1]=integral_[y*stride_+x+1]+row;
      }
    }
  }
  bool clear(double x,double y,double yaw) {
    if(footprint_.size()<3 || !std::isfinite(x+y+yaw)) return false;
    const double c=std::cos(yaw),s=std::sin(yaw),r=map_.getResolution();
    double xmin=1e100,xmax=-1e100,ymin=1e100,ymax=-1e100;
    for(size_t i=0;i<footprint_.size();++i) {
      auto& q=world_[i];const auto& p=footprint_[i];
      q.x=x+c*p.x-s*p.y;q.y=y+s*p.x+c*p.y;
      xmin=std::min(xmin,q.x);xmax=std::max(xmax,q.x);
      ymin=std::min(ymin,q.y);ymax=std::max(ymax,q.y);
    }
    unsigned x0,y0,x1,y1;
    if(!map_.worldToMap(xmin,ymin,x0,y0)||!map_.worldToMap(xmax,ymax,x1,y1)) return false;
    const auto count=integral_[(y1+1)*stride_+x1+1]+integral_[y0*stride_+x0]-
        integral_[y0*stride_+x1+1]-integral_[(y1+1)*stride_+x0];
    if(!count) return true;
    for(unsigned iy=y0;iy<=y1;++iy) for(unsigned ix=x0;ix<=x1;++ix) {
      if(map_.getCost(ix,iy)<254) continue;
      double cx,cy;map_.mapToWorld(ix,iy,cx,cy);bool overlaps=true;
      for(size_t i=0;i<world_.size();++i) {
        const auto& a=world_[i];const auto& b=world_[(i+1)%world_.size()];
        const double nx=a.y-b.y,ny=b.x-a.x;
        double lo=1e100,hi=-1e100;
        for(const auto& q:world_) {const double d=q.x*nx+q.y*ny;lo=std::min(lo,d);hi=std::max(hi,d);}
        const double center=cx*nx+cy*ny,half=.5*r*(std::abs(nx)+std::abs(ny));
        if(center+half<lo-1e-9 || center-half>hi+1e-9) {overlaps=false;break;}
      }
      if(overlaps) return false;
    }
    return true;
  }
 private:
  const costmap_2d::Costmap2D& map_;
  const std::vector<geometry_msgs::Point>& footprint_;
  std::vector<geometry_msgs::Point> world_;
  unsigned stride_;
  std::vector<unsigned> integral_;
};
}
