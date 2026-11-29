#!/usr/bin/perl
# Tests of the Perl tools record, replay and unrec over loopback.
use strict;
use warnings;
use File::Spec;
use File::Temp qw(tempdir);
use IO::Socket::INET;
use IO::Socket::UNIX;
use Test::More;
use Time::HiRes qw(time sleep);

my $tools = File::Spec->rel2abs(shift // 'tools');
my $dir = tempdir(CLEANUP => 1);
chdir $dir or die;

# An unused TCP port.
sub free_port {
	my $s = IO::Socket::INET->new(Listen => 1, LocalAddr => '127.0.0.1') or die;
	return $s->sockport;
}

sub spawn {
	my @cmd = @_;
	my $pid = fork // die;
	if (!$pid) {
		open STDERR, '>>', 'tools.log';
		exec @cmd;
		die "exec @cmd: $!";
	}
	return $pid;
}

sub wait_for {
	my ($cond) = @_;
	for (1 .. 100) {
		return 1 if $cond->();
		sleep 0.05;
	}
	return 0;
}

sub write_file {
	my ($name, $data) = @_;
	open my $f, '>:raw', $name or die;
	print $f $data;
	close $f;
}

# stream name -> concatenated data of a recording
sub streams {
	my ($name) = @_;
	open my $f, '<:raw', $name or die "$name: $!";
	my %got;
	while (defined(my $head = <$f>)) {
		my ($s, $len) = $head =~ /^\d+\.\d{6} (\w+) (\d+)$/ or die "bad record";
		die "short record" unless read($f, my $data, $len) == $len;
		$got{$s} .= $data;
	}
	return \%got;
}

sub chunk {
	my ($t, $name, $data) = @_;
	return sprintf("%.6f %s %d\n%s", $t, $name, length $data, $data);
}

sub nmea {
	my ($body) = @_;
	my $sum = 0;
	$sum ^= ord for split //, $body;
	return sprintf("\$%s*%02X\r\n", $body, $sum);
}

sub gga {
	my ($hms) = @_;
	return nmea("GNGGA,$hms,5200.0,N,00800.0,E,1,12,1.0,100.0,M,45.0,M,,");
}

subtest 'unrec extracts one stream' => sub {
	my $rec = chunk(1, 'a', "one\n1.0 b 3\n") . chunk(2, 'b', "\0\xd3\n") . chunk(3, 'a', "two");
	write_file('u.rec', $rec);
	is(`$tools/unrec a u.rec`, "one\n1.0 b 3\ntwo", 'binary safe, in order');
	is(`$tools/unrec b <u.rec`, "\0\xd3\n", 'reads stdin');
	is(`$tools/unrec c u.rec`, '', 'unknown stream is empty');
	write_file('cut.rec', substr($rec, 0, length($rec) - 1));
	is(`$tools/unrec a cut.rec`, "one\n1.0 b 3\n", 'truncated last chunk dropped');
	write_file('bad.rec', "nonsense\n");
	isnt(system("$tools/unrec a bad.rec 2>/dev/null"), 0, 'bad record fails');
};

subtest 'record listens on a unix socket' => sub {
	my $pid = spawn("$tools/record", '-t', 3, 'x.rec', "dab=unix:$dir/dab.sock");
	ok(wait_for(sub { -S "$dir/dab.sock" }), 'socket created');
	for my $i (1, 2) {
		my $c = IO::Socket::UNIX->new(Peer => "$dir/dab.sock");
		ok($c, "writer $i connects") or next;
		syswrite $c, "writer$i;";
		close $c;
		sleep 0.3;
	}
	is(system("$tools/record -t 1 y.rec dab=unix:$dir/dab.sock 2>/dev/null") != 0, 1,
		'refuses a socket in use');
	waitpid $pid, 0;
	is($?, 0, 'exit status');
	is(streams('x.rec')->{dab}, 'writer1;writer2;', 'data of both writers');
	ok(!-e "$dir/dab.sock", 'socket removed');
};

subtest 'record replaces a stale socket but no other file' => sub {
	my $stale = IO::Socket::UNIX->new(Local => "$dir/stale.sock", Listen => 1) or die;
	close $stale;
	is(system("$tools/record -t 1 s.rec dab=unix:$dir/stale.sock 2>/dev/null"), 0,
		'stale socket');
	write_file('plain', 'keep');
	isnt(system("$tools/record -t 1 s.rec dab=unix:$dir/plain 2>/dev/null"), 0,
		'plain file refused');
	ok(-s 'plain', 'and kept');
};

subtest 'record NTRIP responses' => sub {
	my %reply = (
		icy => "ICY 200 OK\r\nDATA",
		blank => "ICY 200 OK\r\n\r\nDATA",
		http => "HTTP/1.1 200 OK\r\nContent-Type: x\r\n\r\nDATA",
		denied => "HTTP/1.1 401 Unauthorized\r\n\r\n",
		table => "SOURCETABLE 200 OK\r\n",
	);
	for my $name (sort keys %reply) {
		my $srv = IO::Socket::INET->new(Listen => 1, LocalAddr => '127.0.0.1') or die;
		my $port = $srv->sockport;
		my $pid = spawn("$tools/record", '-t', 2, "$name.rec",
			"dab=ntrip://us:pw\@127.0.0.1:$port/MP");
		my $c = $srv->accept;
		sysread $c, my $request, 4096;
		# split to exercise header reassembly
		syswrite $c, substr($reply{$name}, 0, 5);
		sleep 0.1;
		syswrite $c, substr($reply{$name}, 5);
		sleep 0.1;
		close $c;
		waitpid $pid, 0;
		if ($name eq 'icy') {
			like($request, qr{^GET /MP HTTP/1\.0\r\n}, 'request line');
			like($request, qr{Authorization: Basic dXM6cHc=\r\n}, 'credentials');
		}
		if ($name eq 'denied' || $name eq 'table') {
			isnt($?, 0, "$name fails");
		} else {
			is(streams("$name.rec")->{dab}, 'DATA', "$name: header stripped");
		}
	}
};

subtest 'record rejects bad arguments' => sub {
	isnt(system("$tools/record 2>/dev/null"), 0, 'no arguments');
	isnt(system("$tools/record o.rec 2>/dev/null"), 0, 'no source');
	isnt(system("$tools/record o.rec x=ftp://a:1 2>/dev/null"), 0, 'bad scheme');
	isnt(system("$tools/record o.rec nourl 2>/dev/null"), 0, 'no name');
	isnt(system("$tools/record o.rec x=serial:$dir/nodev 2>/dev/null"), 0, 'no device');
};

subtest 'replay into record' => sub {
	# 2025-06-15 23:59:58.2 UTC, so the replay crosses midnight
	my $t = 1750031998.2;
	my $rec = '';
	my @time = ('235958', '235959', '000000', '000001');
	for my $i (0 .. 3) {
		$rec .= chunk($t + $i, 'dab', "dab-$i\0\xd3");
		$rec .= chunk($t + $i, 'ignored', 'x');
		# binary noise, a whole second and a half second GGA, split in two chunks
		my $nmea = "\xb5\x62junk" . gga("$time[$i].00") . gga("$time[$i].50");
		$rec .= chunk($t + $i, 'rover', substr($nmea, 0, 20));
		$rec .= chunk($t + $i, 'rover', substr($nmea, 20));
	}
	write_file('in.rec', $rec);

	my ($ntrip, $port) = (free_port(), free_port());
	my $start = time;
	my $replay = spawn("$tools/replay", "--ntrip=$ntrip", "--gga=$port", '--speed=3', 'in.rec');
	ok(wait_for(sub { IO::Socket::INET->new(PeerAddr => "127.0.0.1:$ntrip") }), 'listening');
	my $out = spawn("$tools/record", '-t', 3, 'out.rec',
		"dab=ntrip://u:p\@127.0.0.1:$ntrip/dab",
		"second=ntrip://127.0.0.1:$ntrip/dab",
		"rover=tcp://127.0.0.1:$port");
	waitpid $replay, 0;
	is($?, 0, 'replay exit status');
	cmp_ok(time - $start, '>=', 1.0, 'keeps the recorded pace (3x)');
	waitpid $out, 0;

	my $got = streams('out.rec');
	my $dab = join '', map { "dab-$_\0\xd3" } 0 .. 3;
	is($got->{dab}, $dab, 'stream data');
	is($got->{second}, $dab, 'two clients on one mountpoint');
	my @date = ('15,06,2025', '15,06,2025', '16,06,2025', '16,06,2025');
	my $expect = join '',
	    map { nmea("GPZDA,$time[$_].00,$date[$_],00,00") . gga("$time[$_].00") } 0 .. 3;
	is($got->{rover}, $expect, '1 Hz GGA, each preceded by a dated ZDA');
};

subtest 'replay rejects unknown mountpoints' => sub {
	write_file('e.rec', chunk(1, 'dab', 'x'));
	my ($ntrip, $port) = (free_port(), free_port());
	my $pid = spawn("$tools/replay", "--ntrip=$ntrip", "--gga=$port", 'e.rec');
	my $c;
	wait_for(sub { $c = IO::Socket::INET->new(PeerAddr => "127.0.0.1:$ntrip") });
	syswrite $c, "GET /nothing HTTP/1.0\r\n\r\n";
	is(sysread($c, my $reply, 100), 0, 'connection closed');
	kill 'TERM', $pid;
	waitpid $pid, 0;
};

done_testing;
