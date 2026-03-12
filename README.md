./waf configure --board CubeOrangePlus
./waf clean
./waf build --target bin/arduplane
./waf --target bin/arduplane --upload

./waf configure --board CubeOrange
./waf clean
./waf build --target bin/arduplane
./waf --target bin/arduplane --upload