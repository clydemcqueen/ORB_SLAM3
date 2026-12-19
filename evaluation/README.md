# Testing

Build:
~~~
cd ORB_SLAM3
./build.sh
~~~

To list the tests:
~~~
cd ORB_SLAM3
ctest --test-dir build -N
~~~

To run the tests:
~~~
cd ORB_SLAM3
ctest --test-dir build --output-on-failure
~~~

The evaluation images are available as zip files on [Google Drive](https://drive.google.com/drive/folders/1UgMJADV_v1uOefqYOUBVC_NqNC55Noz1).