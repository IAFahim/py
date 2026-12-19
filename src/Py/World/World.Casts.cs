namespace Py
{
    public partial struct World
    {
        internal readonly bool StaticTreeCurrent => staticDirty == 0 && builtStaticStamp == staticStamp;
    }
}
