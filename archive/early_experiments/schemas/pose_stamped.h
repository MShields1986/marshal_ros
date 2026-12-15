struct{
	int32 sec;
	uint32 nanosec;
}Time;
struct{
	Time stamp;
	char *[frame_id_size + 1]frame_id;
	uint64 frame_id_size;
	uint64 frame_id_capacity;
}Header;
struct{
	double x;
	double y;
	double z;
}Point;
struct{
	double x;
	double y;
	double z;
	double w;
}Quaternion;
struct{
	Point position;
	Quaternion orientation;
}Pose;
struct{
	Header header;
	Pose pose;
}root;
