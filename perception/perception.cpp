#include "perception.hpp"

// ROS Headers, ros namespace
#include <cmath>
#include <functional>
#include <iterator>
#include <limits>
#include <memory>
#include <numeric>
#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2f/highgui.hpp>
#include <opencv2/imgproc.hpp>
//why all the character pointers? its because theyre all command line parameters 
auto main(int argc, char** argv) -> int {
    //on the documentation it uses "talker as a third parameter in ros::init, why the difference?"
    //actually i think this is because on the documentation its pulled from the ros library versus here we pull it from
    //the rclcpp, in the ros library it seems like we have to initialize and name the node together, in 
    //rlcpp we dont??
    rclcpp::init(argc, argv);

    // "spin" blocks until our node dies
    //what is spinning and why do we do it?
    //so spin() is what allows the ros node to keep running and checking for events on subsribed topics and service calls
    //so why are we spinning a shared pointer, i think this means that mrover_autonomy_starter is the kind of like the group of the nodes we want to put perception in and that mrover_autonomy_starter::Perception means that the Perception node will share the same space in memory as every other node included in mrover_autonomy_starter
    //make_shared makes a shared pointer
    //a shared pointer is??
    //a smart pointer that enables multiple pointers to share ownership of the same object in the heap
    //yes but the pointer itself is stored on the stack so that way when the program is running outside of the scope of the object it will basically deallocate all of the memory, this means you dont got to manually deallocate it
    //so whats a smart pointer?
    // its just a pointer that will deallocate itself when the program goes out of scope
    //imagine a robot that unlpugs itself after each task to save energy

    //so we "spinning" a shared pointer between mrover_autonomy_starter and the perception node?
    rclcpp::spin(std::make_shared<mrover_autonomy_starter::Perception>());
    //just terminates all communication so like all publishers and subscribers
    rclcpp::shutdown();

    return EXIT_SUCCESS;
}

namespace mrover_autonomy_starter {

    // Constructor for the perception() node
    Perception::Perception() : Node("perception") {
        // Subscriber to the input images from the ZED camera topic with a queue size of 1.
        // Every time a node publishes to /zed/left/image, our inline lambda callback forwards frames to the imageCallback() method for processing.
        mImageSubscriber = create_subscription<sensor_msgs::msg::Image>("/zed/left/image", 1, [this](sensor_msgs::msg::Image::ConstSharedPtr const& frame) {
            imageCallback(frame);
        });

        // Create a publisher for our tag topic
        // See: http://wiki.ros.org/ROS/Tutorials/WritingPublisherSubscriber%28c%2B%2B%29
        mTagPublisher = create_publisher<msg::StarterProjectTag>("tag", 1);

        // Store the 50 valid 4x4 IDs (0-49) in a class cv::Ptr variable, extending the lifetime of the dictionary beyond this constructor 
        // and lets detectMarkers() reuse it every frame without copying it.
        mTagDictionary = cv::makePtr<cv::aruco::Dictionary>(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50));
    }

    auto Perception::imageCallback(sensor_msgs::msg::Image::ConstSharedPtr const& imageMessage) -> void {
        // Create a cv::Mat from the ROS image message
        // Note this does not copy the image data, it is basically a small header that points to the actual image data
        cv::Mat imageBGRA{static_cast<int>(imageMessage->height), static_cast<int>(imageMessage->width),
                CV_8UC4, const_cast<uint8_t*>(imageMessage->data.data())};
        cv::Mat image;

        // Convert from BGRA to BGR by removing the alpha (transparency) channel since it isn't used
        cv::cvtColor(imageBGRA, image, cv::COLOR_BGRA2BGR);

        // TODO: implement me! Read the wiki and the function header in perception.hpp for more hints.
        findTagsInImage(image);
        msg::StarterProjectTag selectedTag = selectTag(mTags);

        publishTag(selectedTag);

    }

    auto Perception::findTagsInImage(cv::Mat const& image) -> void { // NOLINT(*-convert-member-functions-to-static)
        // Take a look at OpenCV's documentation: https://docs.opencv.org/4.5.0/d5/dae/tutorial_aruco_detection.html
        // You have mTagDictionary, mTagCorners, and mTagIds member variables already defined!
        // You might want to call getCenterFromTagCorners() and getClosenessMetricFromTagCorners() within this function

        mTags.clear(); // Clear old tags in output vector, since mTags persists across each imageCallback() call as a class variable.

        // TODO: implement me! Read the wiki and the function header in perception.hpp for more hints.
        cv::aruco::detectMarkers(image, mTagDictionary, mTagCorners, mTagIds);
        for (size_t i = 0; i < mTagIds.size(); ++i){

            msg::StarterProjectTag tagMsg;

            tagMsg.tag_id = mTagIds[i];

            auto [cx, cy]= getCenterFromTagCorners(mTagCorners[i]);
            tagMsg.x_tag_center_pixel = cx;
            tagMsg.y_tag_center_pixel = cy;

            tagMsg.closeness_metric= getClosenessMetricFromTagCorners(image, mTagCorners[i]);

            mTags.push_back(tagMsg);

        }
    }

    auto Perception::selectTag(std::vector<msg::StarterProjectTag> const& tags) -> msg::StarterProjectTag { // NOLINT(*-convert-member-functions-to-static)
    if  (tags.size() == 0){
        msg::StarterProjectTag noTag{};
        noTag.tag_id = -1;
        return noTag;
    }   
        // TODO: implement me! Read the wiki and the function header in perception.hpp for more hints.
        // If there isn't a valid tag, you should return a "dummy" tag with ID -1.
        msg::StarterProjectTag best= tags[0];

        for(size_t i =1; i < tags.size(); i++){
            if(tags[i].closeness_metric > best.closeness_metric){
                best = tags[i];
            }
        }
        return best;
    }

    auto Perception::publishTag(msg::StarterProjectTag const& tag) -> void {
        mTagPublisher->publish(tag);
    }

    auto Perception::getClosenessMetricFromTagCorners(cv::Mat const& image, std::vector<cv::Point2f> const& tagCorners) -> float { // NOLINT(*-convert-member-functions-to-static)
        // TODO: implement me! Calculate and return a closeness metric for this tag.
        // The exact calculation is your choice, but it must:
        //   - return a finite value between 0.0F and 1.0F;
        //   - produce smaller values for closer/larger-looking tags;
        //   - produce larger values for farther/smaller-looking tags.
        //
        // HINT: A nearby tag generally occupies more pixels in the image. Consider using the both image and tag dimensions.
        // Read the function header in perception.hpp for more hints.

        float imageArea = static_cast<float>(image.cols * image.rows);
        if (imageArea <= 0.0F){
            return 1.0F;
        }
        
        float tagArea = static_cast<float>(cv::contourArea(tagCorners));
        float ratio = tagArea /imageArea;
        float metric = 1.0F - ratio;

        return std::clamp(metric, 0.0F, 1.0F);
        
    }  

    auto Perception::getCenterFromTagCorners(std::vector<cv::Point2f> const& tagCorners) -> std::pair<float, float> { // NOLINT(*-convert-member-functions-to-static)
        // TODO: implement me! Read the wiki and the function header in perception.hpp for more hints.
    if (tagCorners.size()== 0){
        return {0.0F, 0.0F};
    }
    float sumX = 0.0F;
    float sumY = 0.0F;
    
    for(const auto& corner : tagCorners){

            sumX += corner.x;
            sumY += corner.y;

         }
    float count = static_cast<float>(tagCorners.size());
    return {sumX/ count , sumY /count}
}


} // namespace mrover_autonomy_starter
