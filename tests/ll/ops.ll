target triple = "dsc"

define i64 @add64(i64 %a, i64 %b) { %r = add i64 %a, %b
  ret i64 %r }
define i64 @sub64(i64 %a, i64 %b) { %r = sub i64 %a, %b
  ret i64 %r }
define i64 @shl64(i64 %a, i64 %n) { %r = shl i64 %a, %n
  ret i64 %r }
define i64 @mul64(i64 %a, i64 %b) { %r = mul i64 %a, %b
  ret i64 %r }
define i1 @cmp64(i64 %a, i64 %b) { %r = icmp slt i64 %a, %b
  ret i1 %r }
define i8 @add8(i8 %a, i8 %b) { %r = add i8 %a, %b
  ret i8 %r }
define ptr @selp(i16 %c, ptr %a, ptr %b) { %t = icmp eq i16 %c, 0
  %r = select i1 %t, ptr %a, ptr %b
  ret ptr %r }
define i16 @sw(i16 %x) {
  switch i16 %x, label %d [ i16 0, label %a  i16 1, label %b  i16 2, label %c  i16 7, label %e ]
a: ret i16 10
b: ret i16 20
c: ret i16 30
e: ret i16 70
d: ret i16 0 }
define i16 @icall(ptr %f, i16 %x) { %r = call i16 %f(i16 %x)
  ret i16 %r }
%S = type { i16, i32, i16 }
define void @mk(ptr sret(%S) %out, i16 %a) { %p = getelementptr %S, ptr %out, i32 0, i32 2
  store i16 %a, ptr %p
  ret void }
define i16 @usemk(i16 %a) { %s = alloca %S
  call void @mk(ptr sret(%S) %s, i16 %a)
  %p = getelementptr %S, ptr %s, i32 0, i32 2
  %v = load i16, ptr %p
  ret i16 %v }
declare void @llvm.memcpy.p0.p0.i32(ptr, ptr, i32, i1)
define void @cpy(ptr %d, ptr %s) { call void @llvm.memcpy.p0.p0.i32(ptr %d, ptr %s, i32 40, i1 false)
  ret void }
define void @cpy_small(ptr %d, ptr %s) { call void @llvm.memcpy.p0.p0.i32(ptr align 4 %d, ptr align 4 %s, i32 8, i1 false)
  ret void }
define i32 @sext8(i8 %a) { %r = sext i8 %a to i32
  ret i32 %r }
define i16 @udiv(i16 %a, i16 %b) { %r = udiv i16 %a, %b
  ret i16 %r }
define i32 @sdiv32(i32 %a, i32 %b) { %r = sdiv i32 %a, %b
  ret i32 %r }
define i16 @lots(i16 %a, i16 %b, i16 %c, i16 %d, i16 %e) { %r = add i16 %a, %e
  ret i16 %r }
define i32 @load_index(ptr %p, i16 %i) { %q = getelementptr i32, ptr %p, i16 %i
  %v = load i32, ptr %q
  ret i32 %v }
define void @store_ptr(ptr %p, ptr %v) { store ptr %v, ptr %p
  ret void }
define ptr @load_ptr(ptr %p) { %v = load ptr, ptr %p
  ret ptr %v }
define i16 @ptrcmp(ptr %a, ptr %b) { %c = icmp ult ptr %a, %b
  %r = zext i1 %c to i16
  ret i16 %r }
define i32 @ashr32v(i32 %a, i32 %n) { %r = ashr i32 %a, %n
  ret i32 %r }
define i16 @bigframe(i16 %x) { %buf = alloca [200 x i16]
  %p = getelementptr [200 x i16], ptr %buf, i32 0, i32 150
  store volatile i16 %x, ptr %p
  %v = load volatile i16, ptr %p
  ret i16 %v }
define i16 @charlocal(i16 %x) { %buf = alloca [5 x i8]
  %p = getelementptr [5 x i8], ptr %buf, i32 0, i32 3
  %t = trunc i16 %x to i8
  store volatile i8 %t, ptr %p
  %v = load volatile i8, ptr %p
  %r = zext i8 %v to i16
  ret i16 %r }
