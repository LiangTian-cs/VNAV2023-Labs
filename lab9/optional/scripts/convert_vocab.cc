#include <iostream>
#include "Vocabulary.h"
int main(int argc,char**argv) {
  if(argc!=3) return 2;
  DBoW3::Vocabulary vocabulary(argv[1]);
  std::cout << vocabulary << std::endl;
  vocabulary.save(argv[2]);
  return vocabulary.empty()?1:0;
}
