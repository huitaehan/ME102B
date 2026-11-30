// Fake I/O only, no physical wheel motion.
#include "Arduino.h"
#include <assert.h>
#include "../FireTurret/MixedEncoders.h"
static void left(int state) {
  mockLowPins[34]=(state&2)==0; mockLowPins[39]=(state&1)==0;
  MixedEncoders::leftISR();
}
static void right(bool high) {
  mockLowPins[37]=!high; MixedEncoders::rightISR();
}
int main() {
  MixedEncoders::begin();
  const int up[]={2,0,1,3}, down[]={1,0,2,3};
  for(int state:up) left(state);
  assert(MixedEncoders::snapshot().left==4);
  for(int state:down) left(state);
  assert(MixedEncoders::snapshot().left==0);
  left(0); assert(MixedEncoders::snapshot().leftBad==1);
  MixedEncoders::reset();
  right(false); right(true); right(true); // duplicate callback is not a new edge
  auto s=MixedEncoders::snapshot();
  assert(s.rightRaw==1 && s.rightUnknown==1 && s.rightEstimate==0);
  // Broken A36 can stay LOW or toggle arbitrarily without affecting right count.
  for(int i=0;i<10;++i) {
    mockLowPins[36]=(i%2)==0; MixedEncoders::rightISR();
  }
  assert(MixedEncoders::snapshot().rightRaw==1);
  MixedEncoders::setRightCommand(1); right(false); right(true);
  MixedEncoders::setRightCommand(-1); right(false); right(true);
  s=MixedEncoders::snapshot();
  assert(s.rightRaw==3 && s.rightEstimate==0 && s.rightUnknown==1);
  MixedEncoders::setRightCommand(0); right(false); right(true);
  s=MixedEncoders::snapshot();
  assert(s.rightRaw==4 && s.rightEstimate==0 && s.rightUnknown==2);
  MixedEncoders::reset(); s=MixedEncoders::snapshot();
  assert(s.rightRaw==0 && s.rightEstimate==0 && s.rightUnknown==0 && s.rightDirection==0);
  puts("PASS: left quadrature, right B rising counts, A36 ignored, command direction and unknown coast/manual direction");
}
