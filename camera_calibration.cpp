#include <iostream>
#include <opencv2/opencv.hpp>

void CamNum() {
  int cameraIndex = 0;
  while (true) {
    cv::VideoCapture cap(cameraIndex);
    if (!cap.isOpened()) {
      // If the camera cannot be opened, assume no more cameras exist.
      std::cout << "No more cameras found after index " << cameraIndex - 1 << std::endl;
      break;
    }
    std::cout << "Camera found at index: " << cameraIndex << std::endl;
    cap.release();
    cameraIndex++;
  }
}

int Capture(std::vector<cv::Mat> out, int cam_n)
{
  cv::Mat frame;
  //--- INITIALIZE VIDEOCAPTURE
  cv::VideoCapture cap;
  cap.open(cam_n);
  // check if we succeeded
  if (!cap.isOpened()) {
    std::cerr << "ERROR! Unable to open camera\n";
    return -1;
  }

  //--- GRAB AND WRITE LOOP
  std::cout << "Start grabbing" << std::endl
      << "Press any key to terminate" << std::endl;
  for (;;) {
    cap.read(frame);
    // check if we succeeded
    if (frame.empty()) {
      std::cerr << "ERROR! blank frame grabbed\n";
      break;
    }

    imshow("Live", frame);
    if (cv::waitKey(5) >= 0)
      break;
  }

  return 0;
}

int main() {
  int cam_n;
  std::cout << "Enter Camera Number: ";
  std::cin >> cam_n;
  std::vector<cv::Mat> out;
  CamNum();
  // Capture(out, cam_n);
  // cv::Mat img = cv::Mat::zeros(cv::Size(128, 128), CV_8UC1);
  // cv::findChessboardCorners(img, cv::Size(5, 5), out);
}