"""Offline FLOWER C sensitivity, milliseconds. Never stores an approval."""
import argparse


def budget(spin, feed, motion, down, up, vision, prime, overlap):
    aligned = spin + feed + motion + down + up + vision + prime
    feed_start = aligned + spin - min(spin, overlap)
    return aligned, feed_start, min(6000, max(0, 29000 - 250 - feed_start))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name, value in [('motion', 19040), ('down', 400), ('up', 400), ('vision', 20),
                        ('prime', 0), ('overlap', 3000), ('spin100', None), ('feed100', None)]:
        parser.add_argument('--'+name, type=int, default=value, help='ms, default %(default)s')
    args = vars(parser.parse_args())
    spin, feed = args.pop('spin100'), args.pop('feed100')
    if any(v < 0 for v in args.values()) or not all(args[k] for k in ('motion','down','up','vision')):
        parser.error('Positive times required, except prime and overlap may be zero')
    if (spin, feed) != (None, None) and (not spin or not feed or min(spin,feed) < 0):
        parser.error('Supply both measured 100 percent durations in positive ms')
    rows = [('90%',3000,t) for t in (6000,4000,3000)]
    if spin:
        rows.append(('100%',spin,feed))
    print('Assumptions (ms)', args)
    print('power spin firstFeed aligned secondFeedStart available marginTo25750')
    for power, s, f in rows:
        a, b, window = budget(s,f,**args)
        print(power,s,f,a,b,window,25750-b)
    if not spin:
        print('100% pending measured --spin100 and --feed100')
    print('Sensitivity only. Ejection, accuracy, mechanics and electrical load require verification.')


if __name__ == '__main__':
    main()
