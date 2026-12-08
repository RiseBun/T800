// Candidate generation only. Python independently refines and validates every pose.
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/features/normal_3d_omp.h>
#include <pcl/features/fpfh_omp.h>
#include <pcl/registration/sample_consensus_prerejective.h>
#include <fstream>
#include <iostream>
#include <cmath>

using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;
using Feature = pcl::FPFHSignature33;
using Features = pcl::PointCloud<Feature>;

Cloud::Ptr read(const char* path) {
  Cloud::Ptr cloud(new Cloud);
  std::ifstream file(path, std::ios::binary);
  float xyz[3];
  while (file.read(reinterpret_cast<char*>(xyz), sizeof(xyz)))
    if (std::isfinite(xyz[0]) && std::isfinite(xyz[1]) && std::isfinite(xyz[2]))
      cloud->push_back(Point(xyz[0], xyz[1], xyz[2]));
  if (cloud->size() < 100 || cloud->size() > 200000)
    throw std::runtime_error("Invalid cloud size");
  return cloud;
}

Features::Ptr features(Cloud::Ptr cloud) {
  pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
  pcl::NormalEstimationOMP<Point,pcl::Normal> normal(2);
  normal.setInputCloud(cloud);
  normal.setRadiusSearch(.45);
  // The scene centroid avoids depending on an arbitrary odometry origin.
  Eigen::Vector4f centroid; pcl::compute3DCentroid(*cloud, centroid);
  normal.setViewPoint(centroid.x(),centroid.y(),centroid.z());
  normal.compute(*normals);
  Features::Ptr output(new Features);
  pcl::FPFHEstimationOMP<Point,pcl::Normal,Feature> fpfh;
  fpfh.setNumberOfThreads(2);
  fpfh.setInputCloud(cloud); fpfh.setInputNormals(normals);
  fpfh.setRadiusSearch(.9); fpfh.compute(*output);
  // Remove invalid descriptors together with their corresponding points.
  Cloud valid; Features valid_features;
  for (size_t i=0;i<cloud->size();++i) {
    bool finite=true;
    for (float value:(*output)[i].histogram) finite &= std::isfinite(value);
    if (finite) {valid.push_back((*cloud)[i]); valid_features.push_back((*output)[i]);}
  }
  *cloud=valid; *output=valid_features;
  return output;
}

int main(int argc,char** argv) {
  try {
    if(argc!=4) return 2;
    auto source=read(argv[1]), target=read(argv[2]);
    auto sf=features(source), tf=features(target);
    std::ofstream out(argv[3]); out.precision(10); out<<"[";
    bool first=true;
    for(int trial=0;trial<4;++trial) {
      pcl::SampleConsensusPrerejective<Point,Point,Feature> align;
      align.setInputSource(source); align.setSourceFeatures(sf);
      align.setInputTarget(target); align.setTargetFeatures(tf);
      align.setMaximumIterations(30000);
      align.setNumberOfSamples(3); align.setCorrespondenceRandomness(8);
      align.setSimilarityThreshold(.85f);
      align.setMaxCorrespondenceDistance(.35f); align.setInlierFraction(.5f);
      Cloud moved; align.align(moved);
      if(!align.hasConverged()) continue;
      if(!first) out<<","; first=false;
      auto matrix=align.getFinalTransformation(); out<<"[";
      for(int row=0;row<4;++row) {
        if(row) out<<","; out<<"[";
        for(int col=0;col<4;++col) {if(col) out<<","; out<<matrix(row,col);}
        out<<"]";
      }
      out<<"]"; out.flush();
    }
    out<<"]"; return 0;
  } catch(const std::exception& error) {std::cerr<<error.what()<<std::endl;return 1;}
}
