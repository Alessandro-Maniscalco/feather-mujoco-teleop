// Exact MuJoCo narrow-phase batching. No retained model/data pointers or state.
#include <mujoco/mujoco.h>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>
#include <array>
#include <algorithm>
#include <string>
#include <cstring>
#include <memory>

extern "C" int v2_mujoco_version() { return mj_version(); }

extern "C" int64_t v2_clearances(const mjModel* model, mjData* data,
    const int64_t* first, const int64_t* second, const double* required,
    int64_t count, double* minimum_margin) {
  if (!model || !data || !first || !second || !required || !minimum_margin || count < 0)
    return -2;
  *minimum_margin = std::numeric_limits<double>::infinity();
  for (int64_t index = 0; index < count; ++index) {
    if (first[index] < 0 || second[index] < 0 || first[index] >= model->ngeom ||
        second[index] >= model->ngeom || !std::isfinite(required[index]) || required[index] < 0)
      return -2;
    const double distance = mj_geomDistance(model, data, static_cast<int>(first[index]),
        static_cast<int>(second[index]), required[index] + 1e-8, nullptr);
    if (!std::isfinite(distance)) return -2;
    const double margin = distance - required[index];
    if (margin < *minimum_margin) *minimum_margin = margin;
    if (margin < 0) return index;
  }
  return -1;
}

// Conservative broad phase only. Exact accepted near pairs still use the same
// mj_geomDistance call as the Python oracle. World boxes enclose compiled local
// geom_aabb; a plane uses its signed centre distance minus a bounding sphere.
extern "C" int64_t v2_enclosure(const mjModel* model, mjData* data,
    const int64_t* first, const int64_t* second, const double* clearance,
    const double* scene_error, const double* levers, const double* radius,
    int64_t count, double* minimum_margin, int64_t* queries) {
  if (!model || !data || !first || !second || !clearance || !scene_error ||
      !levers || !radius || !minimum_margin || !queries || count < 0) return -2;
  for (int axis=0; axis<14; ++axis)
    if (!std::isfinite(radius[axis]) || radius[axis]<0) return -2;
  std::vector<std::array<double,6>> boxes(model->ngeom);
  for (int g=0; g<model->ngeom; ++g) {
    const mjtNum* rotation=data->geom_xmat+9*g;
    const mjtNum* local=model->geom_aabb+6*g;
    for (int axis=0; axis<3; ++axis) {
      boxes[g][axis]=data->geom_xpos[3*g+axis];
      boxes[g][axis+3]=0;
      for (int k=0; k<3; ++k) {
        boxes[g][axis]+=rotation[3*axis+k]*local[k];
        boxes[g][axis+3]+=std::abs(rotation[3*axis+k])*local[k+3];
      }
    }
  }
  *minimum_margin=std::numeric_limits<double>::infinity();
  *queries=0;
  for (int64_t i=0; i<count; ++i) {
    const int64_t a=first[i], b=second[i];
    if (a<0 || b<0 || a>=model->ngeom || b>=model->ngeom) return -2;
    double required=clearance[i]+scene_error[i];
    for (int axis=0; axis<14; ++axis) required+=levers[14*i+axis]*radius[axis];
    if (!std::isfinite(required) || required<0) return -2;
    double lower=-std::numeric_limits<double>::infinity();
    const bool pa=model->geom_type[a]==mjGEOM_PLANE, pb=model->geom_type[b]==mjGEOM_PLANE;
    if (pa != pb) {
      const int64_t plane=pa?a:b, geom=pa?b:a;
      lower=-model->geom_rbound[geom];
      for (int axis=0; axis<3; ++axis)
        lower+=(data->geom_xpos[3*geom+axis]-data->geom_xpos[3*plane+axis])*data->geom_xmat[9*plane+3*axis+2];
    } else if (!pa && !pb) {
      double squared=0;
      for (int axis=0; axis<3; ++axis) {
        const double gap=std::max(0., std::abs(boxes[a][axis]-boxes[b][axis])-boxes[a][axis+3]-boxes[b][axis+3]);
        squared+=gap*gap;
      }
      lower=std::sqrt(squared);
    }
    if (lower>required+1e-10) continue;
    ++*queries;
    const double distance=mj_geomDistance(model,data,static_cast<int>(a),static_cast<int>(b),required+1e-8,nullptr);
    if (!std::isfinite(distance)) return -2;
    const double margin=distance-required;
    *minimum_margin=std::min(*minimum_margin,margin);
    if (margin<0) return i;
  }
  return -1;
}

// One full spatial cell. Return every pair still requiring subdivision.
// Pairs omitted at a parent are proved for all its children. A point failure
// uses only fixed clearance/scene uncertainty, never the subdividable radius.
extern "C" int64_t v2_partition(const mjModel* model, mjData* data,
    const int64_t* first, const int64_t* second, const double* base,
    const double* required, int64_t count, int64_t* failed,
    double* minimum_margin, int64_t* queries) {
  if (!model || !data || !first || !second || !base || !required || !failed ||
      !minimum_margin || !queries || count<0) return -2;
  std::vector<std::array<double,6>> boxes(model->ngeom);
  std::vector<unsigned char> box_ready(model->ngeom,0);
  // Descendant cells often contain only one unresolved geometry pair. Compute
  // exactly the same conservative AABB only when that geometry is needed.
  // This cache lives within ONE kinematic state/call, never across cells.
  auto ensure_box=[&](int64_t g) {
    if(box_ready[g])return;
    const mjtNum* rotation=data->geom_xmat+9*g;
    const mjtNum* local=model->geom_aabb+6*g;
    for(int axis=0;axis<3;++axis) {
      boxes[g][axis]=data->geom_xpos[3*g+axis];boxes[g][axis+3]=0;
      for(int k=0;k<3;++k) {
        boxes[g][axis]+=rotation[3*axis+k]*local[k];
        boxes[g][axis+3]+=std::abs(rotation[3*axis+k])*local[k+3];
      }
    }
    box_ready[g]=1;
  };
  *minimum_margin=std::numeric_limits<double>::infinity();*queries=0;
  int64_t nfailed=0;
  for (int64_t i=0;i<count;++i) {
    const int64_t a=first[i],b=second[i];
    if (a<0 || b<0 || a>=model->ngeom || b>=model->ngeom ||
        !std::isfinite(base[i]) || !std::isfinite(required[i]) ||
        base[i]<0 || required[i]<base[i]) return -2;
    double lower=-std::numeric_limits<double>::infinity();
    const bool pa=model->geom_type[a]==mjGEOM_PLANE,pb=model->geom_type[b]==mjGEOM_PLANE;
    if (pa != pb) {
      const int64_t plane=pa?a:b,geom=pa?b:a;
      lower=-model->geom_rbound[geom];
      for (int axis=0;axis<3;++axis)
        lower+=(data->geom_xpos[3*geom+axis]-data->geom_xpos[3*plane+axis])*data->geom_xmat[9*plane+3*axis+2];
    } else if (!pa && !pb) {
      ensure_box(a);ensure_box(b);
      double squared=0;
      for (int axis=0;axis<3;++axis) {
        const double gap=std::max(0.,std::abs(boxes[a][axis]-boxes[b][axis])-boxes[a][axis+3]-boxes[b][axis+3]);
        squared+=gap*gap;
      }
      lower=std::sqrt(squared);
    }
    if (lower>required[i]+1e-10) continue;
    ++*queries;
    const double distance=mj_geomDistance(model,data,static_cast<int>(a),static_cast<int>(b),required[i]+1e-8,nullptr);
    if (!std::isfinite(distance))return -2;
    if (distance<base[i]) {*minimum_margin=distance-base[i];failed[0]=i;return -3;}
    if (distance<required[i])failed[nfailed++]=i;
    else *minimum_margin=std::min(*minimum_margin,distance-required[i]);
  }
  return nfailed;
}

#include <time.h>
static int64_t monotonic_ns() {
  struct timespec stamp;
#ifdef __APPLE__
  // Worker deadlines are in the Python time.monotonic_ns() domain.
  if(clock_gettime(CLOCK_UPTIME_RAW,&stamp))return INT64_MAX;
#else
  if(clock_gettime(CLOCK_MONOTONIC,&stamp))return INT64_MAX;
#endif
  return static_cast<int64_t>(stamp.tv_sec)*1000000000LL+stamp.tv_nsec;
}
struct SparseBodyLevers {
  std::vector<int64_t> offsets;
  std::vector<unsigned char> axes;
  std::vector<double> values;
};
// Same full Cartesian subdivision as the Python oracle, on worker-private data.
// No motion, source-time or commit authority is acquired by a geometric proof.
template<int Axes>
static int64_t spatial_box_impl(const mjModel* model,mjData* data,
    const double* origin,const int64_t* qids,const int64_t* first,const int64_t* second,
    const double* base,const double* levers,const double* centre,const double* radius,
    int64_t count,int64_t deadline,int64_t max_cells,double* margin,int64_t* queries,
    int64_t* cells,int64_t* point_pair,bool factorized,bool validate_constants=true,const SparseBodyLevers* sparse=nullptr) {
  if(!model||!data||!origin||!qids||!first||!second||!base||!levers||!centre||!radius||
      !margin||!queries||!cells||!point_pair||count<0||count>1000000||max_cells<1||max_cells>8191)return -2;
  for(int i=0;i<model->nq;++i)if(!std::isfinite(origin[i]))return -2;
  for(int k=0;k<Axes;++k) {
    if(qids[k]<0||qids[k]>=model->nq||!std::isfinite(centre[k])||!std::isfinite(radius[k])||radius[k]<0)return -2;
    for(int j=0;j<k;++j)if(qids[k]==qids[j])return -2;
  }
  if(validate_constants)for(int64_t i=0;i<count;++i) {
    if(first[i]<0||second[i]<0||first[i]>=model->ngeom||second[i]>=model->ngeom||!std::isfinite(base[i])||base[i]<0)return -2;
    for(int k=0;k<Axes;++k)if(!std::isfinite(levers[Axes*i+k])||levers[Axes*i+k]<0)return -2;
  }
  struct Cell {std::array<double,Axes> c,r;std::vector<int64_t> pairs;};
  Cell root;std::copy(centre,centre+Axes,root.c.begin());std::copy(radius,radius+Axes,root.r.begin());
  root.pairs.resize(count);for(int64_t i=0;i<count;++i)root.pairs[i]=i;
  std::vector<Cell> pending;pending.push_back(std::move(root));
  *margin=std::numeric_limits<double>::infinity();*queries=*cells=0;point_pair[0]=point_pair[1]=-1;
  while(!pending.empty()) {
    if(*cells>=max_cells || (deadline>0 && monotonic_ns()>=deadline))return 2;
    Cell cell=std::move(pending.back());pending.pop_back();++*cells;
    std::copy(origin,origin+model->nq,data->qpos);
    for(int k=0;k<Axes;++k)data->qpos[qids[k]]=cell.c[k];
    mj_kinematics(model,data);
    const int64_t n=cell.pairs.size();std::vector<int64_t>a(n),b(n),failed(n);std::vector<double>fixed(n),required(n);
    for(int64_t at=0;at<n;++at) {
      const auto i=cell.pairs[at];a[at]=first[i];b[at]=second[i];fixed[at]=required[at]=base[i];
      if(sparse && base[i]>0) {
        // Omitted products are exactly zero; positive base preserves even
        // signed-zero arithmetic. Nonzero terms retain original axis order.
        for(int64_t entry=sparse->offsets[i];entry<sparse->offsets[i+1];++entry)
          required[at]+=sparse->values[entry]*cell.r[sparse->axes[entry]];
      } else {
        for(int k=0;k<Axes;++k)required[at]+=levers[Axes*i+k]*cell.r[k];
      }
    }
    double local_margin;int64_t local_queries;
    const auto status=v2_partition(model,data,a.data(),b.data(),fixed.data(),required.data(),n,failed.data(),&local_margin,&local_queries);
    *queries+=local_queries;
    if(status==-2)return -2;
    if(status==-3) {*margin=local_margin;point_pair[0]=a[failed[0]];point_pair[1]=b[failed[0]];return 1;}
    *margin=std::min(*margin,local_margin);
    if(status==0)continue;
    // Each pair is a separate obligation over the ENTIRE current box.
    // Factoring the conjunction avoids a Cartesian product of unrelated
    // subdivision trees. No axis, pair or ordinary/braking state is omitted.
    if(factorized && status>1) {
      if(status>max_cells-*cells-static_cast<int64_t>(pending.size()))return 2;
      for(int64_t at=0;at<status;++at) {
        Cell independent;independent.c=cell.c;independent.r=cell.r;
        independent.pairs.push_back(cell.pairs[failed[at]]);
        pending.push_back(std::move(independent));
      }
      continue;
    }
    std::array<double,Axes> weights{};std::vector<int64_t> unresolved(status);
    for(int64_t at=0;at<status;++at) {
      const auto i=cell.pairs[failed[at]];unresolved[at]=i;
      if(sparse) {
        for(int64_t entry=sparse->offsets[i];entry<sparse->offsets[i+1];++entry) {
          const int k=sparse->axes[entry];
          weights[k]=std::max(weights[k],sparse->values[entry]*cell.r[k]);
        }
      } else {
        for(int k=0;k<Axes;++k)weights[k]=std::max(weights[k],levers[Axes*i+k]*cell.r[k]);
      }
    }
    const int axis=std::max_element(weights.begin(),weights.end())-weights.begin();
    if(cell.r[axis]<=1e-7)return 3;
    cell.r[axis]/=2;cell.pairs=std::move(unresolved);Cell high=cell;
    cell.c[axis]-=cell.r[axis];high.c[axis]+=high.r[axis];
    pending.push_back(std::move(cell));pending.push_back(std::move(high));
  }
  return 0;
}

extern "C" int64_t v2_spatial_box(const mjModel* model,mjData* data,
    const double* origin,const int64_t* qids,const int64_t* first,const int64_t* second,
    const double* base,const double* levers,const double* centre,const double* radius,
    int64_t count,int64_t deadline,int64_t max_cells,double* margin,int64_t* queries,
    int64_t* cells,int64_t* point_pair) {
  return spatial_box_impl<16>(model,data,origin,qids,first,second,base,levers,centre,radius,count,deadline,max_cells,margin,queries,cells,point_pair,false);
}

extern "C" int64_t v2_spatial_box_factorized(const mjModel* model,mjData* data,
    const double* origin,const int64_t* qids,const int64_t* first,const int64_t* second,
    const double* base,const double* levers,const double* centre,const double* radius,
    int64_t count,int64_t deadline,int64_t max_cells,double* margin,int64_t* queries,
    int64_t* cells,int64_t* point_pair) {
  return spatial_box_impl<16>(model,data,origin,qids,first,second,base,levers,centre,radius,count,deadline,max_cells,margin,queries,cells,point_pair,true);
}

// Explicit fourteen-arm/two-neck/one-slide/three-steering proof ABI.
extern "C" int64_t v2_body_spatial_box_factorized(const mjModel* model,mjData* data,
    const double* origin,const int64_t* qids,const int64_t* first,const int64_t* second,
    const double* base,const double* levers,const double* centre,const double* radius,
    int64_t count,int64_t deadline,int64_t max_cells,double* margin,int64_t* queries,
    int64_t* cells,int64_t* point_pair) {
  return spatial_box_impl<20>(model,data,origin,qids,first,second,base,levers,centre,radius,count,deadline,max_cells,margin,queries,cells,point_pair,true);
}

// Exact scalar drift checks for the separately proved flat-floor root policy.
// Bounded pure arithmetic only: safe to call with the owner interpreter lock.
extern "C" int64_t v2_floor_scene_guard(const double* origin,const double* qpos,int64_t nq,
    const int64_t* held,const double* bounds,int64_t nh,const int64_t* tracked,
    const double* reference,int64_t nt,double translation,double rotation,double tracking) {
  if(!origin||!qpos||!held||!bounds||!tracked||!reference||nq<7||nq>256||nh<0||nh>256||nt<0||nt>16||
      !std::isfinite(translation)||translation<=0||!std::isfinite(rotation)||rotation<=0||!std::isfinite(tracking)||tracking<=0)return -2;
  for(int64_t k=0;k<nq;++k)if(!std::isfinite(origin[k])||!std::isfinite(qpos[k]))return -2;
  for(int64_t k=0;k<nh;++k) {
    if(held[k]<7||held[k]>=nq||!std::isfinite(bounds[k])||bounds[k]<=0)return -2;
    if(std::abs(qpos[held[k]]-origin[held[k]])>bounds[k])return 0;
  }
  for(int64_t k=0;k<nt;++k) {
    if(tracked[k]<7||tracked[k]>=nq||!std::isfinite(reference[k]))return -2;
    if(std::abs(qpos[tracked[k]]-reference[k])>tracking)return 0;
  }
  if(std::abs(qpos[2]-origin[2])>translation)return 0;
  double normals[2][3];const double* qs[2]={origin,qpos};
  for(int at=0;at<2;++at) {
    const double w=qs[at][3],x=qs[at][4],y=qs[at][5],z=qs[at][6];
    if(std::abs(w*w+x*x+y*y+z*z-1)>1e-8)return 0;
    normals[at][0]=2*(x*z-w*y);normals[at][1]=2*(y*z+w*x);normals[at][2]=1-2*(x*x+y*y);
  }
  const auto&a=normals[0];const auto&b=normals[1];
  const double x=a[1]*b[2]-a[2]*b[1],y=a[2]*b[0]-a[0]*b[2],z=a[0]*b[1]-a[1]*b[0];
  const double tilt=std::atan2(std::hypot(x,y,z),a[0]*b[0]+a[1]*b[1]+a[2]*b[2]);
  return tilt<=rotation?1:0;
}

// Worker-private native copies own every constant and both identity strings.
// No Python array pointers survive creation. The Python owner retains the model
// and native library for the complete handle lifetime.
struct OwnedBodyBox {
  const mjModel* model;
  int64_t nq, ngeom, count;
  uint64_t signature;
  std::string model_identity, geometry_identity;
  std::array<int64_t,20> qids;
  std::vector<int64_t> first, second;
  std::vector<double> base, levers;
  SparseBodyLevers sparse;
};
static bool body_identity(const char* value) {
  if(!value || strnlen(value,65)!=64)return false;
  for(int k=0;k<64;++k)
    if(!((value[k]>='0'&&value[k]<='9')||(value[k]>='a'&&value[k]<='f')))return false;
  return true;
}
extern "C" void* v2_owned_body_box_create(const mjModel* model,
    const char* model_identity,const char* geometry_identity,
    const int64_t* qids,int64_t axes,const int64_t* first,const int64_t* second,
    const double* base,const double* levers,int64_t count,int64_t columns) {
  if(!model||!qids||!first||!second||!base||!levers||axes!=20||columns!=20||
      count<1||count>1000000||!model_identity||!geometry_identity)return nullptr;
  try {
    auto owned=std::make_unique<OwnedBodyBox>();
    owned->model=model;owned->nq=model->nq;owned->ngeom=model->ngeom;owned->count=count;
    owned->signature=model->signature;
    // Bounds limit borrowed reads; semantic validation uses only owned bytes.
    owned->model_identity.assign(model_identity,strnlen(model_identity,65));
    owned->geometry_identity.assign(geometry_identity,strnlen(geometry_identity,65));
    std::copy(qids,qids+20,owned->qids.begin());
    owned->first.assign(first,first+count);owned->second.assign(second,second+count);
    owned->base.assign(base,base+count);owned->levers.assign(levers,levers+20*count);
    if(owned->model_identity.size()!=64||owned->geometry_identity.size()!=64||
        !body_identity(owned->model_identity.c_str())||!body_identity(owned->geometry_identity.c_str()))return nullptr;
    for(int k=0;k<20;++k) {
      if(owned->qids[k]<0||owned->qids[k]>=owned->nq)return nullptr;
      for(int j=0;j<k;++j)if(owned->qids[k]==owned->qids[j])return nullptr;
    }
    size_t nonzero_levers=0;
    for(int64_t i=0;i<owned->count;++i) {
      if(owned->first[i]<0||owned->second[i]<0||owned->first[i]>=owned->ngeom||owned->second[i]>=owned->ngeom||
          !std::isfinite(owned->base[i])||owned->base[i]<0)return nullptr;
      for(int k=0;k<20;++k) {
        const double value=owned->levers[20*i+k];
        if(!std::isfinite(value)||value<0)return nullptr;
        if(value!=0)++nonzero_levers;
      }
    }
    // Derive only from copied, fully validated owned bytes.
    owned->sparse.offsets.reserve(owned->count+1);
    owned->sparse.axes.reserve(nonzero_levers);
    owned->sparse.values.reserve(nonzero_levers);
    for(int64_t i=0;i<owned->count;++i) {
      owned->sparse.offsets.push_back(owned->sparse.values.size());
      for(int k=0;k<20;++k)if(owned->levers[20*i+k]!=0) {
        owned->sparse.axes.push_back(static_cast<unsigned char>(k));
        owned->sparse.values.push_back(owned->levers[20*i+k]);
      }
    }
    owned->sparse.offsets.push_back(owned->sparse.values.size());
    return owned.release();
  } catch(...) {return nullptr;}
}
extern "C" void v2_owned_body_box_destroy(void* handle) {
  delete static_cast<OwnedBodyBox*>(handle);
}
extern "C" int64_t v2_owned_body_box(const void* handle,const mjModel* model,mjData* data,
    const char* model_identity,const char* geometry_identity,int64_t nq,int64_t ngeom,
    const double* origin,const double* centre,const double* radius,int64_t deadline,
    int64_t max_cells,double* margin,int64_t* queries,int64_t* cells,int64_t* point_pair) {
  if(!handle||!model||!data||!body_identity(model_identity)||!body_identity(geometry_identity))return -2;
  const auto& owned=*static_cast<const OwnedBodyBox*>(handle);
  if(model!=owned.model||model->signature!=owned.signature||data->signature!=owned.signature||
      nq!=owned.nq||ngeom!=owned.ngeom||nq!=model->nq||ngeom!=model->ngeom||
      owned.model_identity!=model_identity||owned.geometry_identity!=geometry_identity||deadline<0)return -2;
  // The unchanged kernel still validates each dynamic origin,centre,radius,
  // deadline/cell bound and all20 dimensions. Only owned constants skip a scan.
  return spatial_box_impl<20>(model,data,origin,owned.qids.data(),owned.first.data(),owned.second.data(),
      owned.base.data(),owned.levers.data(),centre,radius,owned.count,deadline,max_cells,
      margin,queries,cells,point_pair,true,false,&owned.sparse);
}
