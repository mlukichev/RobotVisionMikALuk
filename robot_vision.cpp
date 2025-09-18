#include <iostream>
#include <opencv2/opencv.hpp>
#include <cmath>

struct Camera {
  double fx;
  double cx;
  double fy;
  double cy;
  double k1;
  double p1;
  double p2;
  double k2;
  double k3;
  cv::Mat pos; // Tranformation matrix to convert from camera position to robot position
  std::vector<cv::Point2d> image;
  cv::Mat tag;
};

void ConstructCamera(Camera out, double x, double y, double z, double p, double w, double r, double fx, double cx, double fy, double cy, double k1, double p1, double p2, double k2, double k3, std::vector<cv::Point2d> image, cv::Vec3d tag) {
  cv::Mat pitch = (cv::Mat_<double>(3, 3) <<
    std::cos(p), -std::sin(p), 0,
    std::sin(p), std::cos(p), 0,
    0, 0, 1
  );
  cv::Mat yaw = (cv::Mat_<double>(3, 3) <<
    std::cos(w), 0, std::sin(w),
    0, 1, 0,
    -std::sin(w), 0, std::cos(w)
  );
  cv::Mat roll = (cv::Mat_<double>(3, 3) << 
    1, 0, 0,
    0, std::cos(r), -std::sin(r),
    0, std::sin(r), std::cos(r)
  );
  cv::Mat rot_mat = pitch.mul(yaw).mul(roll);
  out.pos = (cv::Mat_<double>(4, 4) << 
    rot_mat.at<double>(0, 0), rot_mat.at<double>(0, 1), rot_mat.at<double>(0, 2), 0,
    rot_mat.at<double>(1, 0), rot_mat.at<double>(1, 1), rot_mat.at<double>(1, 2), 0,
    rot_mat.at<double>(2, 0), rot_mat.at<double>(2, 1), rot_mat.at<double>(2, 2), 0,
    0, 0, 0, 1
  );
  out.image = image;
  out.tag = (cv::Mat_<double>(4, 1) << 
    tag[0], 
    tag[1], 
    tag[2], 
    1
  );
  out.fx = fx;
  out.cx = cx;
  out.fy = fy;
  out.cy = cy;
  out.k1 = k1;
  out.p1 = p1;
  out.p2 = p2;
  out.k2 = k2;
  out.k3 = k3;
}

/*
TODO:
Implement not succesful case

Create an error message fromat
*/

void TagTransformCam(Camera cam, std::vector<cv::Mat> out) {
  std::vector<cv::Point3d> object;
  
  // half of apritag size
  double hs = 82.25;
  object.push_back(cv::Point3d(-hs, hs, 0));
  object.push_back(cv::Point3d(hs, hs, 0));
  object.push_back(cv::Point3d(hs, -hs, 0));
  object.push_back(cv::Point3d(-hs, -hs, 0));

  cv::Mat cam_mat = (
    cv::Mat_<double>(3, 3) <<
    cam.fx, 0, cam.cx,
    0, cam.fy, cam.cy,
    0, 0, 1
  );

  cv::Mat distortion = (cv::Mat_<double>(5, 1) << 
    cam.k1, 
    cam.p1, 
    cam.p2, 
    cam.k2, 
    cam.k3
  );

  std::vector<cv::Vec3d> tvec;
  std::vector<cv::Mat> rvec;

  bool succ = cv::solvePnPGeneric(
    object,
    cam.image,
    cam_mat,
    distortion,
    rvec,
    tvec,
    false,
    cv::SOLVEPNP_IPPE_SQUARE
  );

  std::cout << std::endl;

  cv::Mat rot1, rot2;

  cv::Rodrigues(rvec[0], rot1);
  cv::Rodrigues(rvec[1], rot2);

  if (succ) {
    cv::Mat mat1 = (cv::Mat_<double>(4, 4) << 
    rot1.at<double>(0, 0), rot1.at<double>(0, 1), rot1.at<double>(0, 2), tvec[0][0],
    rot1.at<double>(1, 0), rot1.at<double>(1, 1), rot1.at<double>(1, 2), tvec[0][1],
    rot1.at<double>(2, 0), rot1.at<double>(2, 1), rot1.at<double>(2, 2), tvec[0][2],
    0, 0, 0, 1
    );
    cv::Mat mat2 = (cv::Mat_<double>(4, 4) <<
    rot2.at<double>(0, 0), rot2.at<double>(0, 1), rot2.at<double>(0, 2), tvec[1][0],
    rot2.at<double>(1, 0), rot2.at<double>(1, 1), rot2.at<double>(1, 2), tvec[1][1],
    rot2.at<double>(2, 0), rot2.at<double>(2, 1), rot2.at<double>(2, 2), tvec[1][2],
    0, 0, 0, 1
    );
    out.push_back(mat1);
    out.push_back(mat2);
  }
}


// Tag is a 4x1 Matrix representing a vector

void GetRobotPositionFromCam(Camera cam, std::vector<cv::Mat> out) {
  std::vector<cv::Mat> transform_cam;
  bool succ;
  TagTransformCam(cam, transform_cam);
  
  out.push_back(cam.tag.mul(transform_cam[0]).mul(cam.pos));
  out.push_back(cam.tag.mul(transform_cam[1]).mul(cam.pos));
}

double GetDif(cv::Mat a, cv::Mat b) {
  return (b.at<double>(3,0)-a.at<double>(3,0))*(b.at<double>(3,0)-a.at<double>(3,0))+(b.at<double>(3,1)-a.at<double>(3,1))*(b.at<double>(3,1)-a.at<double>(3,1))+(b.at<double>(3,2)-a.at<double>(3,2))*(b.at<double>(3,2)-a.at<double>(3,2));
}

// My Cluster algorthim just in case

// void AgglomerateCluster(std::vector<cv::Mat> in, std::vector<cv::Mat> out, int max_size) {
//   std::vector<std::vector<cv::Mat>> clusters;
//   for (int i=0; i<in.size(); ++i) {
//     std::vector<cv::Mat> a;
//     clusters.push_back(a);
//     clusters[i].push_back(in[i]);
//     clusters[i].push_back(in[i]);
//   }
//   int m_size = 1;
//   while (m_size <= 6) {
//     double min_dif = 100000000;
//     int f = -1;
//     int s = -1;
//     for (int i=0; i<clusters.size(); ++i) {
//       for (int j=i+1; j<clusters.size(); ++j) {
//         double dist = GetDif(clusters[i][0], clusters[j][0]);
//         if (dist < min_dif) {
//           f = i;
//           s = j;
//           min_dif = dist;
//         }
//       }
//     }
//     for (int i=1; i<clusters[s].size(); ++i) {
//       clusters[f].push_back(clusters[s][i]);
//     }
//     clusters.erase(clusters.begin()+s);
//     cv::Mat sum = (cv::Mat_<double>(1, 4) << 0, 0, 0, 0);
//     for (int i=1; i<clusters[f].size(); ++i) {
//       sum += clusters[f][i];
//     }
//     clusters[f][0] = sum/(clusters[f].size()-1);
//     for (int i=0; i<clusters.size(); ++i) {
//       if (clusters[i].size()-1 > m_size) {
//         m_size = clusters[i].size()-1;
//       }
//     }
//   }
// }



cv::Vec3d RobotPosition(std::vector<Camera> cams) {
  std::vector<cv::Mat> ovr = std::vector<cv::Mat>(cams.size()*2);
  for (Camera e : cams) {
    std::vector<cv::Mat> pos;
    GetRobotPositionFromCam(e, pos);
    for (cv::Mat m : pos) {
      ovr.push_back(m);
    }
  }
}

int main() {
  return 0;
}